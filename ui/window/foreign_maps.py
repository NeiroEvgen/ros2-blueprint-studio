"""Opening someone else's ROS 2 project as a map in its own window."""
from PySide6 import QtWidgets

from core.i18n import t


class ForeignMapsMixin:
    def on_import_foreign_project(self):
        path = QtWidgets.QFileDialog.getExistingDirectory(self, t("dlg.import_pkg_title"))
        if path:
            return self.open_foreign_map(path)

    def open_foreign_map(self, path):
        from ui.foreign_map_window import ForeignMapWindow
        window = ForeignMapWindow(path)
        window.log.connect(self.system_log)
        self._map_windows = [w for w in getattr(self, "_map_windows", []) if w.isVisible()] + [window]
        window.show()
        return window

    def close_map_windows(self):
        """False if a map window keeps unsaved code and the user chose to stay."""
        return all(window.close() for window in getattr(self, "_map_windows", []) if window.isVisible())
