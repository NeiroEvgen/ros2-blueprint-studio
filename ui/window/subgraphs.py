"""Groups on the canvas: delete/dissolve, entering and leaving a subgraph."""
import logging

from core.i18n import t


class SubgraphsMixin:
    def on_graph_delete(self, graph, with_contents):
        """Delete = dissolve the group (children move out). Ctrl+Delete = delete with contents.
        Plain nodes are simply deleted."""
        selected = graph.selected_nodes()
        if not selected:
            return

        from nodes.group_logic import dissolve_group
        for node in list(selected):
            is_group = node.type_ in ('ros.nodes.RosGroup', 'ros.nodes.RosGroupNode')
            try:
                if is_group:
                    if with_contents:
                        # Ctrl+Del: delete children and terminals together with the group
                        gid = node.get_property('group_uid')
                        for child in list(graph.all_nodes()):
                            if child == node:
                                continue
                            if (child.has_property('parent_group_id')
                                    and child.get_property('parent_group_id') == gid):
                                graph.delete_node(child)
                        graph.delete_node(node)
                        self.system_log(t("log.group_deleted", name=node.name()))
                    else:
                        # Del: dissolve; children move out, terminals are deleted
                        dissolve_group(graph, node)
                        graph.delete_node(node)
                        self.system_log(t("log.group_dissolved", name=node.name()))
                else:
                    # plain node
                    graph.delete_node(node)
            except Exception as e:
                self.system_log(t("log.delete_error", error=e))

        self._refresh_container_counts() if hasattr(self, '_refresh_container_counts') else None

    def enter_subgraph(self, group_node):
        self.current_subgraph = group_node
        name = group_node.get_property('node_name')
        self.navigation_stack.append({"name": name, "node": group_node})
        self.ui.update_breadcrumbs(self.navigation_stack)
        
        # hide everything except this group's children
        gid = group_node.get_property('group_uid')
        graph = group_node.graph
        for node in graph.all_nodes():
            if node == group_node:
                self._set_node_visible(node, False)
            elif node.has_property('parent_group_id') and node.get_property('parent_group_id') == gid:
                self._set_node_visible(node, True)
            else:
                self._set_node_visible(node, False)
        
        self.system_log(t("log.entered_subgraph", name=name))

    def exit_subgraph(self):
        if len(self.navigation_stack) <= 1:
            return
            
        self.navigation_stack.pop()
        self.ui.update_breadcrumbs(self.navigation_stack)
        
        target = self.navigation_stack[-1]
        self.current_subgraph = target["node"]
        
        graph = self.graphs.current(self.ui.tabs.currentIndex())
        
        if self.current_subgraph is None:
            # at Root: show only what is NOT nested in a group.
            for node in graph.all_nodes():
                # a group child is recognised by parent_group_id, not by group_uid
                # (the group itself has group_uid too, and it must not be hidden).
                parent = node.get_property('parent_group_id') \
                    if node.has_property('parent_group_id') else ""
                is_child = bool(parent)
                node.view.setVisible(not is_child)
        else:
            # exited to the parent subgraph
            parent_gid = self.current_subgraph.get_property('group_uid')
            for node in graph.all_nodes():
                if node == self.current_subgraph:
                    node.view.setVisible(False)
                elif node.has_property('parent_group_id') and node.get_property('parent_group_id') == parent_gid:
                    node.view.setVisible(True)
                else:
                    node.view.setVisible(False)
            
        self.system_log(t("log.exited_to", name=target["name"]))

    def _set_node_visible(self, node, visible):
        """Hides/shows a node together with its connections."""
        if hasattr(node, 'view'):
            node.view.setVisible(visible)
        try:
            for port in node.input_ports() + node.output_ports():
                pv = port.view  # PortItem (QGraphicsItem)
                # connected_pipes is a dict or a list depending on the version
                pipes = getattr(pv, 'connected_pipes', None)
                if pipes is None:
                    continue
                iterable = pipes.values() if isinstance(pipes, dict) else pipes
                for pipe in iterable:
                    pipe.setVisible(visible)
        except Exception as e:
            logging.debug(f"pipe visibility skip: {e}")
