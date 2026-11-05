"""Files dropped onto the canvas from the desktop or a folder become part of the project."""
from PySide6 import QtWidgets

from core import file_import, graph_ir
from core.i18n import t
from core.workspace_manager import WorkspaceManager

_MAX_LISTED = 10
_NODE_STEP = 40


class FileDropMixin:
    def on_files_dropped(self, graph, paths, x, y):
        project = self.current_project_path
        if not project:
            self.system_log(t("log.drop_no_project"))
            return
        languages = graph_ir.project_languages(WorkspaceManager.get_project_type(project))
        try:
            plan = file_import.plan_import(project, paths, languages)
        except OSError as e:
            self.system_log(t("log.drop_failed", file=", ".join(paths), error=e))
            return
        replace = False
        if plan.conflicts:
            answer = self._ask_replace_dropped([item.rel for item in plan.conflicts])
            if answer == QtWidgets.QMessageBox.Cancel:
                return
            replace = answer == QtWidgets.QMessageBox.Yes
        result = file_import.apply_import(project, plan, replace=replace)
        self._log_drop(plan, result)

        known = {n.get_property("bound_file") for g in self.graphs.all() for n in g.all_nodes()
                 if n.has_property("bound_file")}
        self.sync_green_nodes()
        self._place_dropped_nodes(graph, [rel for rel in result.green if rel not in known], x, y)
        browser = getattr(self, "file_browser", None)
        if browser is not None:
            browser.refresh_project_files()

    def _ask_replace_dropped(self, rels):
        listed = "\n".join(rels[:_MAX_LISTED])
        if len(rels) > _MAX_LISTED:
            listed += "\n…"
        return QtWidgets.QMessageBox.question(
            self, t("dlg.drop_conflict_title"), t("dlg.drop_conflict_text", count=len(rels), files=listed),
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No | QtWidgets.QMessageBox.Cancel,
            QtWidgets.QMessageBox.No)

    def _place_dropped_nodes(self, graph, rels, x, y):
        """New nodes go where the files were dropped; a node of another language tab stays on its grid."""
        by_file = {n.get_property("bound_file"): n for n in graph.all_nodes() if n.has_property("bound_file")}
        placed = 0
        for rel in rels:
            node = by_file.get(rel)
            if node is not None:
                node.set_pos(x + placed * _NODE_STEP, y + placed * _NODE_STEP)
                placed += 1

    def _log_drop(self, plan, result):
        log = self.system_log
        for key, rels in (("log.drop_added", result.added), ("log.drop_replaced", result.replaced),
                          ("log.drop_kept", result.kept), ("log.drop_identical", result.identical),
                          ("log.drop_converted", result.converted), ("log.drop_bad_name", plan.rejected_names),
                          ("log.drop_foreign", plan.foreign)):
            if rels:
                log(t(key, count=len(rels), files=", ".join(rels[:_MAX_LISTED])))
        if result.trash_dir:
            log(t("log.drop_trash", path=result.trash_dir))
        for path in plan.refused:
            log(t("log.drop_refused", path=path))
        for rel, error in result.failed.items():
            log(t("log.drop_failed", file=rel, error=error))
