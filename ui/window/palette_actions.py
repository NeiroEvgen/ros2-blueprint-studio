"""User palettes: node to palette and back, export and import."""
import os

from PySide6 import QtCore, QtWidgets

from core.i18n import t
from core.workspace_manager import WorkspaceManager
from ui.graph_setup import ALL_NODE_CLASSES


class PaletteActionsMixin:
    def add_user_node_logic(self, code):
        """Recreates a custom node from a palette."""
        try:
            path_parts = code.replace("USER_NODE:", "").split("/")
            palette_name = path_parts[0]
            node_folder = path_parts[1]

            from core import palette_share
            base_dir = os.path.join(palette_share.PALETTES_ROOT, palette_name, node_folder)
            meta_path = os.path.join(base_dir, "node.yaml")

            if not os.path.exists(meta_path): return

            import yaml
            with open(meta_path, 'r', encoding='utf-8') as f:
                meta = yaml.safe_load(f)

            graph = self.graphs.current(self.ui.tabs.currentIndex())

            # unique name: Name, Name_1, Name_2...
            base_name = meta['name']
            existing = {n.name() for n in graph.all_nodes()}
            new_name = base_name
            i = 1
            while new_name in existing:
                new_name = f"{base_name}_{i}"
                i += 1

            node = graph.create_node(meta['type'], name=new_name)

            # properties
            for key, val in meta.get('properties', {}).items():
                try:
                    node.set_property(key, val)
                except Exception:
                    # properties the base class does not have are created
                    try:
                        node.create_property(key, val)
                    except Exception:
                        pass

            # custom ports
            have_in = set(node.inputs().keys())
            have_out = set(node.outputs().keys())
            for p in meta.get('ports', []):
                pname, pdir = p.get('name'), p.get('type')
                if not pname:
                    continue
                try:
                    if pdir == 'in' and pname not in have_in:
                        node.add_input(pname, multi_input=True, display_name=True)
                    elif pdir == 'out' and pname not in have_out:
                        node.add_output(pname, multi_output=True, display_name=True)
                except Exception as pe:
                    self.system_log(t("log.port_skipped", port=pname, error=pe))

            # code from logic.cpp / logic.py
            ext = ".cpp" if "cpp" in meta['type'].lower() else ".py"
            code_path = os.path.join(base_dir, f"logic{ext}")
            if os.path.exists(code_path):
                with open(code_path, 'r', encoding='utf-8') as f:
                    node.set_property("code_content", f.read())

            self.system_log(t("log.user_node_imported", name=new_name))
        except Exception as e:
            self.system_log(t("log.user_node_import_error", error=e))

    def on_save_node_to_palette(self, node):
        palette_name, ok = QtWidgets.QInputDialog.getText(self, t("dlg.save_palette_title"), t("dlg.save_palette_prompt"))
        if not (ok and palette_name): return

        node_name = node.name()
        # Path: <app>/nodes/user_palettes/PaletteName/NodeName/
        from core import palette_share
        base_dir = os.path.join(palette_share.PALETTES_ROOT, palette_name, node_name)
        os.makedirs(base_dir, exist_ok=True)

        # 1. Metadata to YAML (properties, ports)
        meta = {
            "name": node_name,
            "type": node.type_,
            "properties": node.model.custom_properties,
            "ports": ([{"name": p.name(), "type": "in"} for p in node.input_ports()]
                      + [{"name": p.name(), "type": "out"} for p in node.output_ports()])
        }
        
        import yaml
        with open(os.path.join(base_dir, "node.yaml"), 'w', encoding='utf-8') as f:
            yaml.dump(meta, f, sort_keys=False, allow_unicode=True)

        # 2. Code into a file with its native extension so it can be opened in an editor
        code = node.get_property("code_content")
        ext = ".cpp" if "cpp" in node.type_.lower() else ".py"
        with open(os.path.join(base_dir, f"logic{ext}"), 'w', encoding='utf-8') as f:
            f.write(code if code else "")

        self.system_log(t("log.node_saved_palette", node=node_name, palette=palette_name))
        # refresh the palette UI
        p_type = WorkspaceManager.get_project_type(self.current_project_path) if self.current_project_path else "python"
        self.ui.rebuild_palette(ALL_NODE_CLASSES, p_type)

    def _on_node_dropped_to_palette(self, node_id):
        """A node was Alt+dragged onto the palette: save it as a custom node."""
        n = self.graphs.find_node(node_id)
        if n is not None:
            self.on_save_node_to_palette(n)

    def on_export_palette(self):
        from core.palette_share import export_palette, PALETTES_ROOT
        # available palettes
        palettes = []
        if os.path.isdir(PALETTES_ROOT):
            palettes = [d for d in os.listdir(PALETTES_ROOT)
                        if os.path.isdir(os.path.join(PALETTES_ROOT, d))]
        if not palettes:
            self.system_log(t("log.no_palettes"))
            return
        name, ok = QtWidgets.QInputDialog.getItem(
            self, t("dlg.export_palette_title"), t("dlg.export_palette_choose"), palettes, 0, False)
        if not (ok and name):
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, t("dlg.export_palette_as"), f"{name}.bppalette",
            "Blueprint Palette (*.bppalette)")
        if not path:
            return
        try:
            out = export_palette(name, path)
            self.system_log(t("log.palette_exported", path=out))
        except Exception as e:
            self.system_log(t("log.export_failed", error=e))

    def on_import_palette(self):
        from core.palette_share import import_palette
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, t("dlg.import_palette_title"), "", "Blueprint Palette (*.bppalette *.zip)")
        if not path:
            return
        try:
            pname, nodes = import_palette(path)
        except FileExistsError as e:
            ans = QtWidgets.QMessageBox.question(
                self, t("dlg.palette_exists_title"),
                t("dlg.palette_exists_text", name=e))
            if ans != QtWidgets.QMessageBox.Yes:
                return
            try:
                pname, nodes = import_palette(path, overwrite=True)
            except Exception as e2:
                self.system_log(t("log.import_failed", error=e2))
                return
        except Exception as e:
            self.system_log(t("log.import_failed", error=e))
            return

        # refresh the palette in the UI
        p_type = WorkspaceManager.get_project_type(self.current_project_path) \
            if self.current_project_path else "python"
        self.ui.rebuild_palette(ALL_NODE_CLASSES, p_type)
        self.system_log(t("log.palette_imported", name=pname, count=len(nodes), nodes=", ".join(nodes)))


class PaletteDropFilter(QtCore.QObject):
    node_dropped = QtCore.Signal(str)  # node_id

    def eventFilter(self, obj, event):
        if event.type() == QtCore.QEvent.DragEnter:
            if event.mimeData().hasFormat("application/x-bp-node-id"):
                event.acceptProposedAction()
                return True
        elif event.type() == QtCore.QEvent.Drop:
            md = event.mimeData()
            if md.hasFormat("application/x-bp-node-id"):
                node_id = bytes(md.data("application/x-bp-node-id")).decode()
                self.node_dropped.emit(node_id)
                event.acceptProposedAction()
                return True
        return super().eventFilter(obj, event)
