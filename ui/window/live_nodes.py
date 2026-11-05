"""Commands for nodes of the running session: Restart, Freeze/Unfreeze, live parameters."""
from PySide6 import QtWidgets

from core.i18n import t


class LiveNodesMixin:
    def _node_run_spec(self, node):
        """How the node is started in the session (same rule as the launch generator)."""
        from core.process_manager import node_spec
        from core.remote.session import package_name_for
        if not self.current_project_path or not node.has_property('source_file'):
            return None
        bound = node.get_property('bound_file') if node.has_property('bound_file') else None
        return node_spec(node.type_, node.get_property('source_file'),
                         package_name_for(self.current_project_path), bound)

    def _ros_node_name(self, node):
        """Node name in ROS: launch names a C++ node after its file."""
        spec = self._node_run_spec(node)
        return spec["entry"] if spec and spec["language"] == "cpp" else node.name()

    def _background(self, fn, on_done=None, on_fail=None):
        """Docker commands (build, lifecycle, Foxglove) off the UI thread; fn(emit_line)."""
        if not hasattr(self, "_bg_tasks"):
            from ui.qt_worker import TaskHost
            self._bg_tasks = TaskHost()
        return self._bg_tasks.start(fn, on_done=on_done, on_fail=on_fail or self.system_log,
                                    on_line=self.system_log, parent=self)

    def on_restart_selected(self, graph, *args, **kwargs):
        jobs = []
        for node in graph.selected_nodes():
            spec = self._node_run_spec(node)
            if spec is None:
                self.system_log(t("log.restart_no_file", name=node.name()))
                continue
            jobs.append((node.name(), spec))
        if not jobs:
            return
        pm = self.process_manager

        def work(emit):
            for name, spec in jobs:
                pm.restart_node(name, emit, rebuild_cpp=spec["language"] == "cpp", spec=spec)
        self._background(work)

    def on_freeze_selected(self, graph, target_state, *args, **kwargs):
        """
        Freeze = deactivate, Unfreeze = activate (configure first if needed): managed (lifecycle)
        nodes, through the parameter bridge, locally or on the robot connected on the Remote tab.
        """
        from core.param_client import ParamBridgeError, drive_lifecycle, match_node
        guesses = [self._ros_node_name(n) for n in graph.selected_nodes()]
        if not guesses:
            return
        target = self._param_target()
        if target is None:
            self.system_log(t("lc.no_target"))
            return
        key, make_transport, _, _ = target
        goal = "active" if target_state == "activate" else "inactive"
        bridge = self._param_bridge

        def work(emit):
            try:
                nodes = bridge.get(key, make_transport).list_nodes()
            except ParamBridgeError as e:
                emit(str(e))
                return
            client = bridge.get(key, make_transport)
            for guess in guesses:
                node = match_node(nodes, guess)
                if node is None:
                    emit(t("lc.not_running", name=guess))
                    continue
                try:
                    before, steps, after = drive_lifecycle(client, node, goal)
                except ParamBridgeError as e:
                    emit(f"{node}: {e}")
                    continue
                emit(t("lc.changed", node=node, before=before, after=after, steps=" → ".join(steps))
                     if steps else t("lc.already", node=node, state=after))
        self._background(work)

    def _param_target(self):
        """(key, make_transport, where, remote) of the graph that is running now, or None."""
        from core import param_client as pc
        rp = getattr(self, "remote_panel", None)
        if rp is not None and rp.connected:
            s = rp.session
            return (("remote", id(s.ssh)), lambda: pc.SSHTransport(s.ssh, pc.remote_command(s.profile)),
                    t("params.where_remote", target=s.profile.display()), True)
        cm = self.container_manager
        if cm is not None and getattr(cm, "container", None) is not None:
            name = cm.container_name
            return (("local", name), lambda: pc.PipeTransport(pc.local_argv(name)),
                    t("params.where_local"), False)
        return None

    def _close_param_bridge(self):
        if self._param_bridge is not None:
            self._background(lambda emit: self._param_bridge.close())

    def on_params_selected(self, graph, *args, **kwargs):
        from ui.params_window import ParamsWindow
        target = self._param_target()
        if target is None:
            QtWidgets.QMessageBox.information(self, t("menu.parameters").strip(), t("params.no_target"))
            return
        key, make_transport, where, remote = target
        selected = graph.selected_nodes()
        guess = self._ros_node_name(selected[0]) if selected else None
        bridge = self._param_bridge
        win = ParamsWindow(lambda: bridge.get(key, make_transport), self.current_project_path,
                           real_robot=self._real_robot or remote, where=where, initial_node=guess, parent=self)
        win.log.connect(self.system_log)
        win.show()
        return win
