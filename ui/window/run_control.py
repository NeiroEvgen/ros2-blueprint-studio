"""Run/Stop, Foxglove and the execution context (where commands run, Real robot isolation)."""
import os

from PySide6 import QtCore

from core.container_config import ContainerConfigStore, resolved_env
from core.execution_context import resolve_context
from core.i18n import t
from core.ros_process import DeployWorker


class RunControlMixin:
    def on_visualize(self):
        mode = self.ui.actions['viz_mode'].currentText()

        if mode.startswith("X11"):
            # classic mode: just a reminder, the RViz node opens its window on Run
            self.system_log(t("log.x11_hint"))
            return

        # === Foxglove ===
        if not self.container_manager or not self.container_manager.container:
            self.system_log(t("log.session_not_running"))
            return
        # the first start installs foxglove_bridge with apt (minutes): off the UI thread,
        # otherwise the window froze and Windows offered to kill Studio
        button = self.ui.actions['visualize']
        button.setEnabled(False)
        manager = self.container_manager

        def done(_):
            button.setEnabled(True)
            # open Foxglove in the browser, auto-connecting to ws://localhost:8765
            import webbrowser
            url = ("https://app.foxglove.dev/?ds=foxglove-websocket"
                   "&ds.url=ws%3A%2F%2Flocalhost%3A8765")
            webbrowser.open(url)
            self.system_log(t("log.foxglove_opened"))

        def fail(error):
            button.setEnabled(True)
            self.system_log(t("log.foxglove_error", error=error))

        self._background(lambda emit: manager.start_foxglove_bridge(emit), on_done=done, on_fail=fail)

    def on_run_project(self):
        if not self.current_project_path:
            self.system_log(t("log.no_project"))
            return
        if not self.container_manager:
            self.system_log(t("log.docker_unavailable"))
            return
        if self._deploy_running():
            # the previous run is still stopping: a new worker would drop the reference to a live QThread -> abort
            self.system_log(t("log.deploy_still_stopping"))
            return

        # 1. Generate/save the graph into the project files first
        self.system_log(t("log.generating"))
        ok, apt_packages = self._save_now()
        if not ok:
            self.system_log(t("log.generate_failed_abort"))
            return
        self.watcher.start_watching(os.path.join(self.current_project_path, "src"))

        self.ui.actions['run'].setEnabled(False)
        self.ui.actions['stop'].setEnabled(True)
        self.system_log(t("log.starting"))

        
        env = {}
        try:
            store = ContainerConfigStore(self.current_project_path)
            env = resolved_env(store.get("main"))
        except Exception as e:
            self.system_log(t("log.env_skipped", error=e))
        # The session runs with host networking on Linux: without this, nodes of a "local"
        # simulation joined the DDS domain of real robots on the same network and could
        # publish to them. Only Real robot mode opens the session to the network.
        env["ROS_LOCALHOST_ONLY"] = "0" if self._real_robot else "1"
        self.container_manager.extra_env = env
        self.system_log(t("log.network_open") if self._real_robot else t("log.network_isolated"))

        # 2. Deploy in a separate thread
        self.deploy_worker = DeployWorker(self.container_manager, self.current_project_path, extra_apt_packages=apt_packages)
        self.deploy_worker.sys_signal.connect(self.system_log)
        self.deploy_worker.ros_signal.connect(self.ros_log)
        self.deploy_worker.finished_signal.connect(self.on_deploy_finished)
        self.deploy_worker.start()
        QtCore.QTimer.singleShot(1500, self._refresh_context)

    def _deploy_running(self):
        w = getattr(self, "deploy_worker", None)
        return bool(w is not None and w.isRunning())

    def on_deploy_finished(self):
        """Called when DeployWorker has finished."""
        self.ui.actions['run'].setEnabled(True)
        self.ui.actions['stop'].setEnabled(False)
        self.system_log(t("log.deploy_finished"))
        self._refresh_context()

    def on_stop_project(self):
        # stop the worker and the container if they are running
        if self._deploy_running():
            self.deploy_worker.stop()
            # on_deploy_finished re-enables Run once the worker has really finished
            self.ui.actions['run'].setEnabled(False)
        else:
            self.ui.actions['run'].setEnabled(True)
        self.ui.actions['stop'].setEnabled(False)
        self.system_log(t("log.stopped"))
        self._close_param_bridge()
        self._refresh_context()

    def _project_target(self):
        if not self.current_project_path:
            return None
        try:
            return ContainerConfigStore(self.current_project_path).get("main").get("target")
        except Exception:
            return None

    def _refresh_context(self):
        connected, rhost, rcontainer = getattr(self, "_remote", (False, "", ""))
        if connected:
            # connected to a remote target: it takes priority over the local container,
            # Sync / Build go there.
            self._exec_ctx = resolve_context({"type": "ssh", "host": rhost},
                                             bool(rcontainer), rcontainer, self._real_robot)
        else:
            cm = self.container_manager
            active = bool(cm and getattr(cm, "container", None) is not None)
            name = getattr(cm, "container_name", "") if cm else ""
            self._exec_ctx = resolve_context(self._project_target(), active, name,
                                             self._real_robot)
        if hasattr(self.ui, "context_badge"):
            self.ui.context_badge.set_context(self._exec_ctx)
        proj = os.path.basename(self.current_project_path) if self.current_project_path else "no project"
        self.setWindowTitle(f"ROS2 Blueprint Studio — {proj}  ·  [{self._exec_ctx.label()}]")

    def _load_real_robot_flag(self):
        target = self._project_target() or {}
        self._real_robot = bool(target.get("real_robot", False))
        btn = self.ui.actions.get("real_robot")
        if btn:
            btn.blockSignals(True); btn.setChecked(self._real_robot); btn.blockSignals(False)

    def _on_remote_changed(self, connected, host, container):
        self._remote = (connected, host, container)
        self._close_param_bridge()       # the target changed: the next window starts a bridge there
        if hasattr(self.library_manager, "set_remote_connected"):
            self.library_manager.set_remote_connected(connected)
        self._refresh_context()
        if hasattr(self, "file_browser") and self.current_project_path:
            session = self.remote_panel.session if connected else None
            self.file_browser.set_sources(os.path.join(self.current_project_path, "src"), session)

    def on_real_robot_toggled(self, checked):
        self._real_robot = bool(checked)
        if self.current_project_path:
            try:
                store = ContainerConfigStore(self.current_project_path)
                cfg = store.get("main")
                cfg.setdefault("target", {})["real_robot"] = self._real_robot
                store.save(cfg)
            except Exception as e:
                self.ui.console_sys.append(t("log.real_robot_not_saved", error=e))
        self._refresh_context()
        self.system_log(t("log.target_robot") if self._real_robot else t("log.target_sim"))
        if self._deploy_running():
            self.system_log(t("log.network_next_run"))
