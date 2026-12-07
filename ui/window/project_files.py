"""Files <-> nodes: green marks, rescan, external edits."""
import os

from core import layout as project_layout
from core.i18n import t

class ProjectFilesMixin:
    # Default node types used for green-marked files.
    IMPORT_NODE_TYPES = {
        'cpp': 'ros.cpp.CppCustomNode',
        'python': 'ros.py.PyStringPubNode',
    }

    @staticmethod
    def _node_binds(node, lang, filename, rel):
        """The node is already bound to this file (new: by bound_file, old: by file name)."""
        if (('cpp' in node.type_) != (lang == 'cpp')):
            return False
        bound = node.get_property('bound_file')
        if bound:
            return bound == rel
        return node.get_property('source_file') == filename and "/" not in rel.split("/", 1)[-1]

    def _ensure_file_node(self, path, langs, rel):
        """File node for a green non-code file (CMakeLists.txt, package.xml, header...). Returns 1 if created."""
        from core import build_marks
        from core.node_sources import code_hash
        if any(n.has_property('bound_file') and n.get_property('bound_file') == rel
               and n.type_ == self.project_manager.FILE_NODE_TYPE
               for g in self.graphs.all() for n in g.all_nodes()):
            return 0
        lang = build_marks.node_language(rel)
        if lang not in langs:
            lang = "cpp" if "cpp" in langs else "python"
        graph = self.graphs.for_language(lang)
        try:
            with open(os.path.join(path, "src", rel), 'r', encoding='utf-8') as f:
                code = f.read()
        except (OSError, UnicodeDecodeError) as e:
            self.system_log(t("log.node_failed", file=rel, error=e))
            return 0
        try:
            taken = len(graph.all_nodes())
            node = graph.create_node(self.project_manager.FILE_NODE_TYPE, name=os.path.basename(rel),
                                     pos=[(taken % 4) * 320, (taken // 4) * 220])
            for prop, val in (('bound_file', rel), ('code_content', code), ('code_sync_hash', code_hash(code))):
                if not node.has_property(prop):
                    node.create_property(prop, val)
                node.set_property(prop, val)
            return 1
        except Exception as e:
            self.system_log(t("log.node_failed", file=rel, error=e))
            return 0

    def sync_green_nodes(self):
        """Green-marked files (Files tab) -> canvas nodes bound to the file on disk.
        Removing the mark does NOT delete the node: it may have wires and settings."""
        path = getattr(self, "current_project_path", None)
        if not path:
            return 0
        from core import build_marks, graph_ir
        from core.node_sources import code_hash
        from core.workspace_manager import WorkspaceManager
        langs = graph_ir.project_languages(WorkspaceManager.get_project_type(path))
        self.project_manager.sync_file_nodes(os.path.join(path, "src"))
        nodes, plain = build_marks.green_node_files(path, langs)
        created = 0
        for lang, filename, rel in nodes:
            graph = self.graphs.for_language(lang)
            if any(n.has_property('bound_file') and self._node_binds(n, lang, filename, rel)
                   for g in self.graphs.all() for n in g.all_nodes()):
                continue
            try:
                full = os.path.join(path, "src", rel)
                with open(full, 'r', encoding='utf-8') as f:
                    code = f.read()
                stem = os.path.splitext(filename)[0]
                taken = len(graph.all_nodes())
                node_type = self.IMPORT_NODE_TYPES[lang]
                if lang == 'python' and rel.startswith('foreign/'):
                    node_type = 'ros.py.PyCustomNode'
                node = graph.create_node(node_type, name=stem,
                                         pos=[(taken % 4) * 320, (taken // 4) * 220])
                for prop, val in (('source_file', filename), ('bound_file', rel),
                                  ('code_content', code), ('code_sync_hash', code_hash(code))):
                    if not node.has_property(prop):
                        node.create_property(prop, val)
                    node.set_property(prop, val)
                created += 1
            except Exception as e:
                self.system_log(t("log.node_failed", file=filename, error=e))
        for rel in plain:
            created += self._ensure_file_node(path, langs, rel)
        if created:
            self._refresh_container_counts()
            self.system_log(t("log.green_nodes", count=created))
        return created

    def on_manual_rescan(self, graph, *args, **kwargs):
        selected = graph.selected_nodes()
        if not selected: return
        for node in selected:
            if not node.has_property('source_file') or not self.current_project_path:
                continue
            filename = node.get_property('source_file')
            full_path = self._node_source_path(node)
            if not full_path:
                self.system_log(t("log.rescan_not_found", file=filename))
                continue
            with open(full_path, 'r', encoding='utf-8') as f: content = f.read()
            ports = self.watcher._scan_ports(content, full_path)
            self.on_file_changed_externally(filename, content, ports)
            self.system_log(t("log.rescanned", file=filename))

    def _node_source_path(self, node):
        """Node file on disk: bound_file (green mark) or src/cpp|python/<source_file>."""
        src = os.path.join(self.current_project_path, "src")
        bound = node.get_property('bound_file') if node.has_property('bound_file') else None
        filename = node.get_property('source_file') or ""
        lang = "cpp" if "cpp" in node.type_ else "python"
        candidates = [os.path.join(src, bound)] if bound else []
        candidates += [os.path.join(project_layout.ProjectLayout(self.current_project_path).code_dir(lang), filename),
                       os.path.join(src, filename)]          # old layout: code directly in src/
        return next((p for p in candidates if filename and os.path.isfile(p)), None)

    def on_file_changed_externally(self, path, content, ports):
        """A node file was changed outside (editor): sync code and ports into the node."""
        try:
            self.project_manager.sync_node_from_file(
                path, content, ports,
                graphs=self.graphs.all(),
                log_callback=self.system_log)
        except Exception as e:
            self.system_log(t("log.sync_error", error=e))
