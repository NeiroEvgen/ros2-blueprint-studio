"""Wires and ports: names follow wires, and new ports inject code into the node."""
from core.i18n import t


class WiringMixin:
    # ---------- wires, topics and services ----------
    # ROS connects nodes by name: the Topic/Service fields decide, the wire only draws it.
    # So a wire copies the name from the side that owns it (publisher -> subscriber,
    # server -> client), and a changed name follows its wires. Loading a project does not
    # emit these signals: saved fields stay as they are.
    # field -> which end of the wire owns the name: "out" (publisher) or "in" (server)
    _WIRED_NAMES = (("topic_name", "out"), ("service_name", "in"))

    @staticmethod
    def _wired_peers(node, field, owner_side):
        """Nodes on this node's owning side (outputs for topics, inputs for services) that have the field."""
        ports = node.output_ports() if owner_side == "out" else node.input_ports()
        return [p.node() for port in ports for p in port.connected_ports() if p.node().has_property(field)]

    def _sync_name(self, field, owner, follower):
        name = owner.get_property(field)
        if name and follower.get_property(field) != name:
            follower.set_property(field, name)
            key = "log.topic_synced" if field == "topic_name" else "log.service_synced"
            self.system_log(t(key, node=follower.name(), topic=name, source=owner.name()))

    def _on_port_connected(self, in_port, out_port):
        src, dst = out_port.node(), in_port.node()
        for field, owner_side in self._WIRED_NAMES:
            if src.has_property(field) and dst.has_property(field):
                owner, follower = (src, dst) if owner_side == "out" else (dst, src)
                self._sync_name(field, owner, follower)

    def _on_property_changed(self, node, name, value):
        for field, owner_side in self._WIRED_NAMES:
            if name == field:
                for peer in self._wired_peers(node, field, owner_side):
                    self._sync_name(field, node, peer)

    def _topic_mismatches(self):
        """(field, owner, follower, owner's name, follower's name) for wired nodes whose names differ."""
        found = []
        for g in self.graphs.all():
            for node in g.all_nodes():
                for field, owner_side in self._WIRED_NAMES:
                    if not node.has_property(field):
                        continue
                    for peer in self._wired_peers(node, field, owner_side):
                        if peer.get_property(field) != node.get_property(field):
                            found.append((field, node.name(), peer.name(),
                                          node.get_property(field), peer.get_property(field)))
        return found

    def on_add_port_clicked(self, graph, port_type, port_color):
        selected_nodes = graph.selected_nodes()
        for node in selected_nodes:
            # Logic to generate unique port name
            short_type = port_type.split('/')[-1].lower()
            base_name = f"out_{short_type}"
            count = 1
            while f"{base_name}_{count}" in node.outputs().keys(): count += 1
            name = f"{base_name}_{count}"
            
            node.add_output(name, multi_output=True, display_name=True, color=port_color)
            
            # Helper to inject code (delegated to project manager logic or inline)
            self.inject_code_port(node, name, port_type, "pub")

    def on_add_input_clicked(self, graph, port_type, port_color):
        selected_nodes = graph.selected_nodes()
        for node in selected_nodes:
            short_type = port_type.split('/')[-1].lower()
            base_name = f"in_{short_type}"
            count = 1
            while f"{base_name}_{count}" in node.inputs().keys(): count += 1
            name = f"{base_name}_{count}"
            
            node.add_input(name, multi_input=True, display_name=True, color=port_color)
            self.inject_code_port(node, name, port_type, "sub")

    def inject_code_port(self, node, port_name, port_type_ros, mode):
        """Injects publisher/subscriber code into the node text at the markers."""
        if not node.has_property('code_content'): return
        current = node.get_property('code_content')
        parts = port_type_ros.split('/')
        pkg = parts[0]
        cls = parts[-1]
        new_code = current
        
        if 'cpp' in node.type_:
            cpp_type = f"{pkg}::msg::{cls}"
            if mode == "pub":
                var_name = f"pub_{port_name}_"
                if "// [AUTO-GEN-VARS]" in new_code: 
                    new_code = new_code.replace("// [AUTO-GEN-VARS]", f"// [AUTO-GEN-VARS]\n    std::shared_ptr<rclcpp::Publisher<{cpp_type}>> {var_name};")
                if "// [AUTO-GEN-PUBS]" in new_code: 
                    new_code = new_code.replace("// [AUTO-GEN-PUBS]", f"// [AUTO-GEN-PUBS]\n    {var_name} = this->create_publisher<{cpp_type}>(\"{{topic_name}}_{port_name}\", 10);")
            else:
                var_name = f"sub_{port_name}_"
                if "// [AUTO-GEN-SUBS]" in new_code:
                    line = (f"        {var_name} = this->create_subscription<{cpp_type}>(\n"
                            f"            \"{{topic_name}}_{port_name}\", 10, \n"
                            f"            [this](const {cpp_type} & msg){{ RCLCPP_INFO(this->get_logger(), \"Got {port_name}\"); }});")
                    new_code = new_code.replace("public:", f"public:\n    rclcpp::Subscription<{cpp_type}>::SharedPtr {var_name};")
                    new_code = new_code.replace("// [AUTO-GEN-SUBS]", f"// [AUTO-GEN-SUBS]\n{line}")
        else:
            if mode == "pub":
                if "# [AUTO-GEN-PUBS]" in new_code: 
                    new_code = new_code.replace("# [AUTO-GEN-PUBS]", f"# [AUTO-GEN-PUBS]\n        self.pub_{port_name} = self.create_publisher({cls}, '{{topic_name}}_{port_name}', 10)")
            else:
                if "# [AUTO-GEN-SUBS]" in new_code:
                    cb = f"\n    def callback_{port_name}(self, msg):\n        self.get_logger().info(f'Got {port_name}')"
                    sub = f"        self.sub_{port_name} = self.create_subscription({cls}, '{{topic_name}}_{port_name}', self.callback_{port_name}, 10)"
                    new_code = current.replace("# [AUTO-GEN-SUBS]", f"# [AUTO-GEN-SUBS]{cb}\n{sub}")
                    
        if new_code != current: 
            node.set_property('code_content', new_code)
