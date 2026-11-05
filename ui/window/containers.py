"""Deploy groups: assigning nodes to containers and the per-group node counts."""
from PySide6 import QtWidgets

from core.container_config import safe_group_name
from core.i18n import t


class ContainersMixin:
    def on_assign_container(self, graph, *args, **kwargs):
        """Assigns a deploy group (container_group property) to the selected nodes."""
        selected = graph.selected_nodes()
        if not selected:
            self.system_log(t("log.select_nodes_first"))
            return

        existing = ["main"]
        if hasattr(self, 'container_settings') and self.container_settings.store:
            existing = self.container_settings.group_names()

        name, ok = QtWidgets.QInputDialog.getItem(
            self, t("dlg.assign_title"),
            t("dlg.assign_prompt"),
            existing, 0, True)
        if not (ok and name):
            return
        gname = safe_group_name(name)

        for node in selected:
            if not node.has_property('container_group'):
                try:
                    node.create_property('container_group', gname)
                except Exception:
                    pass
            node.set_property('container_group', gname)

        # new group: create a default config for it
        if hasattr(self, 'container_settings') and self.container_settings.store \
                and gname not in self.container_settings.group_names():
            from core.container_config import make_config
            self.container_settings.store.save(make_config(gname))
            self.container_settings.refresh_groups()

        self._refresh_container_counts()
        self.system_log(t("log.assigned", count=len(selected), group=gname))

    def _refresh_container_counts(self):
        """Node count per group in the UI."""
        if not hasattr(self, 'container_settings') or not self.container_settings.store:
            return
        counts = {}
        for graph in self.graphs.all():
            for node in graph.all_nodes():
                g = "main"
                if node.has_property('container_group'):
                    g = node.get_property('container_group') or "main"
                counts[g] = counts.get(g, 0) + 1
        self.container_settings.refresh_groups(node_counts=counts)
