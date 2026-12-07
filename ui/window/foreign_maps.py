"""Opening someone else's ROS 2 project as a map in its own window."""
from PySide6 import QtWidgets

from core import code_transfer
from core.i18n import t


class ForeignMapsMixin:
    def on_import_foreign_project(self):
        path = QtWidgets.QFileDialog.getExistingDirectory(self, t("dlg.import_pkg_title"))
        if path:
            return self.open_foreign_map(path)

    def open_foreign_map(self, path):
        from ui.foreign_map_window import ForeignMapWindow
        window = ForeignMapWindow(path, target=self._transfer_target)
        window.log.connect(self.system_log)
        window.transferred.connect(self._on_code_transferred)
        self._map_windows = [w for w in getattr(self, "_map_windows", []) if w.isVisible()] + [window]
        window.show()
        return window

    def _transfer_target(self):
        """Where a map window may move a node: the open project and its languages, or None."""
        from core import graph_ir
        from core.workspace_manager import WorkspaceManager
        project = getattr(self, "current_project_path", None)
        if not project:
            return None
        return project, graph_ir.project_languages(WorkspaceManager.get_project_type(project))

    def _on_code_transferred(self, project, payload=None):
        """New canvas nodes of moved code get the ports the map knew, keep their layout from the map and
        their wires to each other; several of them may become one super node."""
        if project != getattr(self, "current_project_path", None):
            return
        self.sync_green_nodes()
        payload = payload or {}
        items = payload.get("nodes", [])
        placed = []
        for item in items:
            node = self._bound_node(item["entry"])
            if node is not None:
                self._give_ports(node, item)
            placed.append(node)
        self._place_like_map(items, placed)
        wires = 0
        for i, out_name, j, in_name in code_transfer.batch_wires(items):
            source, target = placed[i], placed[j]
            if source is None or target is None or source.graph is not target.graph:
                continue
            out_port, in_port = source.get_output(out_name), target.get_input(in_name)
            if out_port is not None and in_port is not None and in_port not in out_port.connected_ports():
                out_port.connect_to(in_port)
                wires += 1
        if wires:
            self.system_log(t("log.transfer_wired", count=wires))
        group = payload.get("group")
        nodes = [n for n in placed if n is not None]
        if group and len(nodes) > 1:
            self._pack_into_group(nodes, group)
        browser = getattr(self, "file_browser", None)
        if browser is not None:
            browser.refresh_project_files()

    def _bound_node(self, rel):
        return next((n for g in self.graphs.all() for n in g.all_nodes()
                     if n.has_property("bound_file") and n.get_property("bound_file") == rel), None)

    @staticmethod
    def _port_color(msg_type):
        lower = (msg_type or "").lower()
        return (255, 152, 0) if "twist" in lower else (255, 235, 59) if "string" in lower else (255, 255, 255)

    def _give_ports(self, node, item):
        outputs, inputs = set(node.outputs()), set(node.inputs())
        for port in item.get("ports", []):
            color = self._port_color(port.get("type"))
            if port["mode"] == "pub" and port["name"] not in outputs:
                node.add_output(port["name"], multi_output=True, display_name=True, color=color)
                outputs.add(port["name"])
            elif port["mode"] == "sub" and port["name"] not in inputs:
                node.add_input(port["name"], multi_input=True, display_name=True, color=color)
                inputs.add(port["name"])
        # the template fields of a code container: the moved code sets its own name and topics
        if item.get("ros_name") and node.has_property("node_name"):
            node.set_property("node_name", item["ros_name"].lstrip("/"))
        for field in ("class_name", "topic_name"):
            if node.has_property(field):
                node.set_property(field, "")
        node.update()

    @staticmethod
    def _place_like_map(items, placed):
        """The first node stays where Studio put it, the others keep their offsets from the map."""
        anchor = next(((n, item) for n, item in zip(placed, items) if n is not None), None)
        if anchor is None or len(items) < 2:
            return
        node0, item0 = anchor
        x0, y0 = node0.pos()
        for node, item in zip(placed, items):
            if node is not None and node is not node0 and node.graph is node0.graph:
                node.set_pos(x0 + item["pos"][0] - item0["pos"][0], y0 + item["pos"][1] - item0["pos"][1])

    def _pack_into_group(self, nodes, name):
        from nodes.group_logic import create_group_from_selection, expose_ports
        graph = nodes[0].graph
        if any(n.graph is not graph for n in nodes):
            self.system_log(t("log.transfer_group_languages"))
            return
        graph.clear_selection()
        for node in nodes:
            node.set_selected(True)
        group, message = create_group_from_selection(graph, name=name)
        if group is None:
            self.system_log(t("ui.group_error", msg=message))
        else:
            expose_ports(graph, group, nodes)
            self.system_log(t("ui.group_created", name=group.name()))

    def close_map_windows(self):
        """False if a map window keeps unsaved code and the user chose to stay."""
        return all(window.close() for window in getattr(self, "_map_windows", []) if window.isVisible())
