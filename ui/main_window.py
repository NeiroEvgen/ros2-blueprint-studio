import logging
import os
import sys
import traceback
from functools import partial
from PySide6 import QtWidgets, QtCore

# === CORE MODULES ===
from core.docker_manager import RosContainerManager
from core.execution_context import resolve_context, ExecutionContext
from core.project_manager import ProjectManager
from core.file_watcher import FileWatcher
from core.export_manager import ExportManager 
from core.workspace_manager import WorkspaceManager
from core.i18n import t
from core import settings
from ui.scroll import scrollable
from ui.graph_set import GraphSet
from core import layout as project_layout
from core.ros_process import DeployWorker
from core.container_config import ContainerConfigStore, safe_group_name, resolved_env
from core.project_importer import import_ros2_package
from ui.container_settings import ContainerSettingsPanel
from core.process_manager import ProcessManager
from core.param_client import BridgeHolder

# === UI MODULES ===
from ui.ui_manager import UiManager
from ui.dashboard import ConsoleDashboard
from ui.docker_panel import DockerPanel
from ui.library_manager import LibraryManager
from ui.graph_setup import setup_graphs, ALL_NODE_CLASSES
from ui.properties_window import PropertiesWindow
from ui.window.run_control import RunControlMixin
from ui.window.live_nodes import LiveNodesMixin
from ui.window.wiring import WiringMixin
from ui.window.project_actions import ProjectActionsMixin
from ui.window.subgraphs import SubgraphsMixin
from ui.window.palette_actions import PaletteActionsMixin, PaletteDropFilter
from ui.window.project_files import ProjectFilesMixin
# === NODES ===
from nodes.base import MSG_COLORS

class RosVisualRunner(
        RunControlMixin,
        LiveNodesMixin,
        WiringMixin,
        ProjectActionsMixin,
        SubgraphsMixin,
        PaletteActionsMixin,
        ProjectFilesMixin,
        QtWidgets.QMainWindow,
):
    def __init__(self, project_path=None):
        super().__init__()
        self.current_project_path = project_path
        self.auto_route_enabled = False  # off by default
        self.route_settings = {
            "color": "#ffffff",
            "msg_type": "std_msgs/msg/String",
            "protocol": "RMW_IMPLEMENTATION_DEFAULT"
        }
        
        # 1. UI Setup
        self.ui = UiManager(self)
        self.ui.setup_ui()
        self._palette_drop = PaletteDropFilter()
        self.ui.node_palette.installEventFilter(self._palette_drop)
        self._palette_drop.node_dropped.connect(self._on_node_dropped_to_palette)
        self.dashboard = ConsoleDashboard()
        self._exec_ctx = ExecutionContext()
        self._remote = (False, "", "")   # connected, user@host, container
        self._real_robot = False
        self._param_bridge = BridgeHolder()   # live parameters (Parameters window)

        # 4. Docker Connect
        
        self.container_manager = None
        try:
            self.container_manager = RosContainerManager()
        except Exception: 
            self.system_log(t("log.docker_missing"))
        self.process_manager = ProcessManager(self.container_manager)
        self.docker_panel = DockerPanel(self.container_manager) if self.container_manager else QtWidgets.QLabel(t("dock.unavailable"))
        self.library_manager = LibraryManager(self.container_manager) if self.container_manager else QtWidgets.QLabel(t("dock.unavailable"))
        
        if hasattr(self.ui, 'console_ros'):
            # find the QTabWidget that holds our console (it may not be the direct parent)
            tab_widget = self.ui.console_ros.parent()
            while tab_widget and not isinstance(tab_widget, QtWidgets.QTabWidget):
                tab_widget = tab_widget.parent()
                
            if tab_widget:
                idx = tab_widget.indexOf(self.ui.console_ros)
                if idx != -1:
                    # replace the old text console with the table
                    tab_widget.removeTab(idx)
                    self._console_tab_widget = tab_widget
                    self._console_tab_keys = {}          # tab page -> title key

                    def add_tab(widget, key, at=None):
                        page = widget if key == "tab.dashboard" else scrollable(widget)
                        if at is None:
                            tab_widget.addTab(page, t(key))
                        else:
                            tab_widget.insertTab(at, page, t(key))
                        self._console_tab_keys[page] = key
                        return page

                    add_tab(self.dashboard, "tab.dashboard", at=idx)
                    add_tab(self.docker_panel, "tab.docker")
                    add_tab(self.library_manager, "tab.libraries")
                    self.container_settings = ContainerSettingsPanel(
                        get_docker_manager=lambda: self.container_manager)
                    add_tab(self.container_settings, "tab.containers")
                    from ui.remote_panel import RemotePanel
                    from ui.file_browser import FileBrowser
                    self.remote_panel = RemotePanel()
                    self.remote_panel.log.connect(self.system_log)
                    self.remote_panel.connection_changed.connect(self._on_remote_changed)
                    add_tab(self.remote_panel, "tab.remote")
                    self.file_browser = FileBrowser()
                    self.file_browser.log.connect(self.system_log)
                    self.file_browser.marks_changed.connect(self.sync_green_nodes)
                    add_tab(self.file_browser, "tab.files")
        # 2. Graph Setup (delegated to ui/graph_setup.py)
        self.graph_py, self.graph_cpp, self.f_py, self.f_cpp = setup_graphs(
            self.ui.tabs, self.resolve_node_type, self.on_graph_delete,
            single=bool(settings.get("single_canvas")),
        )

        # 2.1 Properties Window
        self.graphs = GraphSet(self.graph_py, self.graph_cpp)
        self.properties_win = PropertiesWindow(self.graph_py, self.graph_cpp, self)
        self.properties_win.hide()

        self.setup_graph_signals()

        # 3. Core Managers
        self.project_manager = ProjectManager(self.graph_py, self.graph_cpp)
        self.watcher = FileWatcher()
        self.watcher.file_changed.connect(self.on_file_changed_externally)

        # 5. Connect Actions
        self.connect_actions()
        self.ui.actions['real_robot'].toggled.connect(self.on_real_robot_toggled)
        self._refresh_context()
        self.current_subgraph = None
        self.navigation_stack = [{"name": t("ui.root"), "node": None}]

        # 6. Init Logic
        if self.current_project_path:
            # Delay slightly to ensure UI is ready
            QtCore.QTimer.singleShot(100, lambda: self.on_load_project_init(self.current_project_path))
        else:
            self.ui.rebuild_palette(ALL_NODE_CLASSES, "python")
            self.ui.set_visible_graph("python")

    def setup_graph_signals(self):
        """Connects graph signals for opening the editor and the settings."""
        for graph in self.graphs.all():
            graph.node_double_clicked.connect(self.on_node_double_clicked)
            graph.port_connected.connect(self._on_port_connected)
            graph.property_changed.connect(self._on_property_changed)
            self.setup_graph_context_menus(graph)

    def on_node_double_clicked(self, node):
        """
        Double click: group -> enter it; plain node -> code.
        Ctrl + double click -> properties window.
        """
        if not node:
            return

        modifiers = QtWidgets.QApplication.keyboardModifiers()
        ctrl_held = bool(modifiers & QtCore.Qt.ControlModifier)

        is_group = node.type_ in ('ros.nodes.RosGroup', 'ros.nodes.RosGroupNode') \
            or node.has_property('internal_nodes')

        # Ctrl + double click -> properties only
        if ctrl_held:
            self.properties_win.set_node(node)
            self.properties_win.show()
            self.system_log(t("log.opened_properties", name=node.name()))
            return

        # plain double click on a group -> enter it
        if is_group:
            self.enter_subgraph(node)
            return

        # plain double click on a plain node -> code only
        if node.has_property('code_content'):
            if not self.current_project_path:
                self.system_log(t("log.open_project_first"))
                return
            
            self.project_manager.open_node_in_editor(node, self.current_project_path)
            self.watcher.start_watching(os.path.join(self.current_project_path, "src"))
            self.system_log(t("log.opened_code", name=node.name()))
    def connect_actions(self):
        """Connects the toolbar buttons."""
        self.ui.actions['run'].clicked.connect(self.on_run_project)
        self.ui.actions['stop'].clicked.connect(self.on_stop_project)
        self.ui.actions['clear'].clicked.connect(self.on_clear_graph)
        self.ui.actions['export_docker'].clicked.connect(self.on_export_docker)
        if 'import_pkg' in self.ui.actions:
            self.ui.actions['import_pkg'].clicked.connect(self.on_import_foreign_project)
        self.ui.actions['visualize'].clicked.connect(self.on_visualize)
        self.ui.actions['export_palette'].clicked.connect(self.on_export_palette)
        self.ui.actions['import_palette'].clicked.connect(self.on_import_palette)
        self.ui.actions['save'].clicked.connect(self.on_save_project)
        self.ui.actions['open'].clicked.connect(self.on_open_project)

    def retranslate_tabs(self):
        """Titles of the bottom panel tabs (Dashboard/Docker/Libraries/Containers/Remote/Files)."""
        tabs = getattr(self, "_console_tab_widget", None)
        for page, key in getattr(self, "_console_tab_keys", {}).items():
            idx = tabs.indexOf(page) if tabs is not None else -1
            if idx >= 0:
                tabs.setTabText(idx, t(key))
        if hasattr(self.ui, "retranslate"):
            self.ui.retranslate()

    def system_log(self, text):
        ctx = getattr(self, "_exec_ctx", None)
        prefix = ctx.short() + " " if ctx else ""
        self.ui.console_sys.append(f"{prefix}{text}")

    def ros_log(self, text):
        self.dashboard.process_log(text)

    # === CORE LOGIC ===

    def resolve_node_type(self, code):
        """Determines node type from dropped mime data"""
        if code.startswith("USER_NODE:"):
            self.add_user_node_logic(code)
            return None
        if code and "." in code: return code # Direct class path
        return None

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

    def setup_graph_context_menus(self, graph):
        """Adds custom actions (add port, rescan) to right-click menu"""
        try: 
            root_menu = graph.context_menu() 
        except TypeError: 
            root_menu = graph.context_menu
            
        root_menu.add_separator()

        # v0.6.0: deploy groups
        root_menu.add_command(" " + t("menu.assign_container"), partial(self.on_assign_container, graph))
        root_menu.add_command(" " + t("menu.restart_node"), partial(self.on_restart_selected, graph))
        root_menu.add_command(" " + t("menu.freeze"), partial(self.on_freeze_selected, graph, 'deactivate'))
        root_menu.add_command(" " + t("menu.unfreeze"), partial(self.on_freeze_selected, graph, 'activate'))
        root_menu.add_command(" " + t("menu.parameters"), partial(self.on_params_selected, graph))
        root_menu.add_separator()

        # Manual Rescan Action
        root_menu.add_command(" " + t("menu.rescan"), partial(self.on_manual_rescan, graph))
        root_menu.add_separator()
        
        # Add Output Ports
        out_menu = root_menu.add_menu(t("menu.add_output"))
        for name, color in MSG_COLORS.items():
            short_name = name.split('/')[-1]
            out_menu.add_command(t("menu.add_port", name=short_name), partial(self.on_add_port_clicked, graph, name, color))
            
        # Add Input Ports
        in_menu = root_menu.add_menu(t("menu.add_input"))
        for name, color in MSG_COLORS.items():
            short_name = name.split('/')[-1]
            in_menu.add_command(t("menu.add_port", name=short_name), partial(self.on_add_input_clicked, graph, name, color))

