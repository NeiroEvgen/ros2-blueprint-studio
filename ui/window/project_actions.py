"""Project lifecycle in the window: Save, Open, Load, Export, closing the window."""
import os
import sys
import traceback

from PySide6 import QtCore, QtWidgets

from core import layout as project_layout
from core.export_manager import ExportManager
from core.i18n import t
from core.workspace_manager import WorkspaceManager
from ui.graph_setup import ALL_NODE_CLASSES


class ProjectActionsMixin:
    @staticmethod
    def _save_result(res):
        """
        save_project returns (True, apt_deps) on success and False on failure.
        Normalize to (ok, apt_deps) so callers do not fail on unpacking.
        """
        if isinstance(res, tuple):
            return bool(res[0]), (res[1] if len(res) > 1 else set())
        return bool(res), set()

    def _save_now(self):
        """Save the current project -> (ok, apt_deps); a successful Save clears "unsaved changes"."""
        for field, owner, follower, owner_name, follower_name in self._topic_mismatches():
            key = "log.topic_mismatch" if field == "topic_name" else "log.service_mismatch"
            self.system_log(t(key, pub=owner, sub=follower, pub_topic=owner_name, sub_topic=follower_name))
        ok, deps = self._save_result(self.project_manager.save_project(self.current_project_path))
        if ok:
            self._mark_clean()
        return ok, deps

    def _mark_clean(self):
        for g in self.graphs.all():
            try:
                g.undo_stack().setClean()
            except Exception:
                pass

    def _has_unsaved_changes(self):
        if not self.current_project_path:
            return False
        for g in self.graphs.all():
            try:
                if not g.undo_stack().isClean():
                    return True
            except Exception:
                pass
        return False

    def closeEvent(self, event):
        """
        Close: ask about unsaved changes, stop the run and background tasks and wait for
        their threads; destroying a live QThread aborts the process.
        """
        if not self.close_map_windows():
            event.ignore()
            return
        fb = getattr(self, "file_browser", None)
        if fb is not None and not fb._confirm_discard():
            event.ignore()
            return
        if self._has_unsaved_changes():
            ans = QtWidgets.QMessageBox.question(
                self, t("dlg.close_title"), t("dlg.save_before_close"),
                QtWidgets.QMessageBox.Save | QtWidgets.QMessageBox.Discard
                | QtWidgets.QMessageBox.Cancel)
            if ans == QtWidgets.QMessageBox.Cancel:
                event.ignore()
                return
            if ans == QtWidgets.QMessageBox.Save and not self._save_now()[0]:
                self.system_log(t("log.save_failed_close_cancelled"))
                event.ignore()
                return
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            leftovers = self.shutdown_background()
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        event.accept()
        if leftovers:
            # A thread missed the timeout (e.g. docker pull). A live QThread cannot be destroyed
            # (abort), and waiting longer hangs the window. The process is exiting anyway.
            sys.stderr.write(f"[close] background threads still running: {leftovers}; exiting\n")
            sys.stderr.flush()
            os._exit(0)

    def shutdown_background(self, timeout_ms=15000):
        """Stops run/build/sync and waits for the threads. Returns the names of those that did not stop."""
        leftovers = []
        worker = getattr(self, "deploy_worker", None)
        if worker is not None and worker.isRunning():
            worker.stop()
            if not worker.wait(timeout_ms):
                leftovers.append("deploy")
        bg = getattr(self, "_bg_tasks", None)
        if bg is not None:
            bg.wait_all(timeout_ms)
            if bg.busy:
                leftovers.append("node commands")
        for name in ("remote_panel", "file_browser"):
            panel = getattr(self, name, None)
            if panel is not None and hasattr(panel, "shutdown") and not panel.shutdown(timeout_ms):
                leftovers.append(name)
        self._param_bridge.close()
        return leftovers

    def on_save_project(self):
        if not self.current_project_path:
            self.system_log(t("log.no_project"))
            return
        ok, _ = self._save_now()
        self.system_log(t("log.project_saved") if ok else t("log.save_failed"))
        self._log_save_warnings()

    def _log_save_warnings(self):
        """Generator/CMake linter warnings after Save -> system log."""
        for text in getattr(self.project_manager, "last_warnings", []) or []:
            self.system_log(t("save.warning", text=text))

    def _offer_layout_migration(self, path):
        """Old project with ROS files outside src/: offer to move them (with a backup)."""
        lay = project_layout.ProjectLayout(path)
        legacy = lay.legacy_items()
        if not legacy:
            return False
        ans = QtWidgets.QMessageBox.question(
            self, t("layout.legacy_title"), t("layout.legacy_question", count=len(legacy)),
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
        if ans != QtWidgets.QMessageBox.Yes:
            return False
        report = project_layout.migrate(path)
        self.system_log(t("layout.migration_done", summary=report.summary()))
        return True

    def on_open_project(self):
        """Open another project from disk (like "Open from Disk..." in the launcher)."""
        if self.current_project_path:
            ans = QtWidgets.QMessageBox.question(
                self, t("dlg.open_project_title"),
                t("dlg.save_before_open"),
                QtWidgets.QMessageBox.Save | QtWidgets.QMessageBox.Discard
                | QtWidgets.QMessageBox.Cancel)
            if ans == QtWidgets.QMessageBox.Cancel:
                return
            if ans == QtWidgets.QMessageBox.Save:
                ok, _ = self._save_now()
                if not ok:
                    self.system_log(t("log.save_failed_open_cancelled"))
                    return
        root = WorkspaceManager.get_workspace_root()
        path = QtWidgets.QFileDialog.getExistingDirectory(self, t("dlg.open_folder_title"), root)
        if path:
            self.on_load_project_init(path)

    def on_clear_graph(self):
        graph = self.graphs.current(self.ui.tabs.currentIndex())
        graph.clear_session()
        self.system_log(t("log.graph_cleared"))

    def on_export_docker(self):
        if not self.current_project_path:
            self.system_log(t("log.no_project"))
            return
        # generate up-to-date files from the graph first
        self.system_log(t("log.export_generating"))
        if not self._save_now()[0]:
            self.system_log(t("log.export_generate_failed"))
            return
        try:
            self.system_log(t("log.export_running"))
            zip_path = ExportManager.export_to_portable_package(self.current_project_path)
            self.system_log(t("log.export_complete", path=zip_path))
            QtWidgets.QMessageBox.information(
                self, t("dlg.export_complete_title"),
                t("dlg.export_complete_text", path=zip_path)
            )
        except Exception as e:
            self.system_log(t("log.export_failed", error=e))
            traceback.print_exc()

    def on_load_project_init(self, path):
        """Load a project and adapt the UI to it."""
        self.current_project_path = path
        self._close_param_bridge()
        self._offer_layout_migration(path)
        p_type = WorkspaceManager.get_project_type(path)
        self.ui.set_visible_graph(p_type)
        self.ui.rebuild_palette(ALL_NODE_CLASSES, p_type)
        self.project_manager.load_project(path)
        if self.project_manager.load_failed_path:
            self.system_log(t("log.state_unreadable"))
        self.watcher.start_watching(os.path.join(path, "src"))
        if hasattr(self, 'container_settings'):
            self.container_settings.set_project(path)
        if hasattr(self, "remote_panel"):
            self.remote_panel.set_project(path)
        if hasattr(self.library_manager, "set_project"):
            self.library_manager.set_project(path)
        if hasattr(self, "file_browser"):
            self.file_browser.set_sources(os.path.join(path, "src"), None)
            self._refresh_container_counts()
        self.sync_green_nodes()
        self._load_real_robot_flag()
        self._refresh_context()
        self._mark_clean()                 # loading and green nodes are not user edits
        self.system_log(t("log.project_loaded", path=path, type=p_type.upper()))
