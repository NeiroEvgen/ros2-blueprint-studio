"""
A map of someone else's ROS 2 project: nodes, wires, code.

A window of its own on purpose: Save, CMake and launch generation of the main window work on their
own graphs and cannot reach this folder. Studio does not change the original of foreign code: an
edit needs a copy, or an explicit choice of the original (with a git check and, without git, a second
question).
"""
import hashlib
import os
import threading

from NodeGraphQt import BaseNode, NodeGraph
from PySide6 import QtCore, QtWidgets

from core import code_transfer as ct
from core import foreign_project as fp
from core import graph_layout
from core import live_graph
from core.i18n import t
from ui.code_editor import CodeEditor, CodeHighlighter, mode_for_path
from ui.qt_worker import TaskHost

READ_ONLY, COPY, ORIGINAL = "read_only", "copy", "original"
_PORT_COLORS = {fp.PUB: (80, 200, 120), fp.SUB: (80, 200, 120), fp.SERVICE: (90, 160, 255),
                fp.CLIENT: (90, 160, 255), fp.ACTION_SERVER: (200, 130, 255), fp.ACTION_CLIENT: (200, 130, 255)}
_UNRESOLVED_COLOR = (230, 90, 90)
_LIVE_COLOR = (240, 180, 60)
_NODE_COLORS = {"cpp": (45, 70, 110), "python": (45, 95, 70)}
_ROLE_COLORS = {fp.ROLE_PLUGIN: (85, 65, 105), fp.ROLE_HELPER: (70, 72, 78), fp.ROLE_LIVE: (110, 85, 40)}
_NODE_TYPE = "ros.foreign.ForeignMapNode"
_LEVEL_COLORS = {ct.OK: "#5bbf7a", ct.WARN: "#e0a040", ct.DANGER: "#e06060"}
_MAX_LISTED = 12
# A map window is never garbage collected: destroying a NodeGraph together with its window corrupted
# the heap (0xC0000374, a crash some time later). A closed window only clears its canvas.
_KEEP_ALIVE = []


class ForeignMapNode(BaseNode):
    """A node of the map. Not in the palette and not known to the generators."""
    __identifier__ = "ros.foreign"
    NODE_NAME = "ForeignMapNode"


class SlideToConfirm(QtWidgets.QSlider):
    """Confirms only when the handle is dragged to the far end: a Yes button gets clicked without reading."""
    confirmed = QtCore.Signal()

    def __init__(self, parent=None):
        super().__init__(QtCore.Qt.Horizontal, parent)
        self.setRange(0, 100)
        self.setFocusPolicy(QtCore.Qt.NoFocus)      # no way there with the keyboard or by holding Enter
        self.setMinimumHeight(40)
        self.setStyleSheet(
            "QSlider::groove:horizontal { height: 28px; border-radius: 6px; background: #3a3f44; }"
            "QSlider::handle:horizontal { width: 64px; border-radius: 6px; background: #d9534f; }")
        self.sliderReleased.connect(self._on_released)

    def mousePressEvent(self, event):
        # only the handle moves it: some styles jump to a click on the groove, even at the far end
        option = QtWidgets.QStyleOptionSlider()
        self.initStyleOption(option)
        handle = self.style().subControlRect(QtWidgets.QStyle.CC_Slider, option,
                                             QtWidgets.QStyle.SC_SliderHandle, self)
        if handle.contains(event.position().toPoint()):
            super().mousePressEvent(event)
        else:
            event.ignore()

    def wheelEvent(self, event):
        event.ignore()

    def _on_released(self):
        if self.value() == self.maximum():
            self.confirmed.emit()
        else:
            self.setValue(0)


class SlideConfirmDialog(QtWidgets.QDialog):
    """A warning that is answered by dragging a slider. Enter and Esc both mean no."""

    def __init__(self, title, text, hint, parent=None):
        super().__init__(parent)
        self.setWindowTitle(title)
        self.setMinimumWidth(480)
        layout = QtWidgets.QVBoxLayout(self)
        label = QtWidgets.QLabel(text)
        label.setWordWrap(True)
        layout.addWidget(label)
        layout.addWidget(QtWidgets.QLabel(hint))
        self.slider = SlideToConfirm(self)
        self.slider.confirmed.connect(self.accept)
        layout.addWidget(self.slider)
        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Cancel)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)


class LiveRunDialog(SlideConfirmDialog):
    """The warning before running foreign code, with what the run needs. A wrong argument keeps the dialog open."""

    def __init__(self, title, text, hint, launch_args="", fake_tf=False, parent=None, root=None):
        super().__init__(title, text, hint, parent)
        self.root = root
        layout = self.layout()
        self.ed_args = QtWidgets.QLineEdit(launch_args)
        self.ed_args.setPlaceholderText(t("fmap.live_args_hint"))
        self.ed_args.setToolTip(t("fmap.live_args_tip"))
        self.chk_fake_tf = QtWidgets.QCheckBox(t("fmap.live_fake_tf"))
        self.chk_fake_tf.setToolTip(t("fmap.live_fake_tf_tip"))
        self.chk_fake_tf.setChecked(fake_tf)
        self.lbl_error = QtWidgets.QLabel()
        self.lbl_error.setStyleSheet("color: #e06060;")
        self.lbl_error.setWordWrap(True)
        self.lbl_error.hide()
        for position, widget in enumerate((QtWidgets.QLabel(t("fmap.live_args")), self.ed_args, self.chk_fake_tf,
                                           self.lbl_error), start=1):
            layout.insertWidget(position, widget)
        self.launch_args = []

    def accept(self):
        try:
            self.launch_args = live_graph.parse_launch_args(self.ed_args.text())
        except ValueError as e:     # also an unclosed quote
            self._refuse(t("fmap.live_args_bad", text=e))
            return
        missing = live_graph.missing_src_paths(self.launch_args, self.root) if self.root else []
        if missing:
            path, suggestion = missing[0]
            self._refuse(t("fmap.live_args_no_file_hint", path=path, suggestion=suggestion) if suggestion
                         else t("fmap.live_args_no_file", path=path))
            return
        super().accept()

    def _refuse(self, text):
        self.lbl_error.setText(text)
        self.lbl_error.show()
        self.slider.setValue(0)


def transfer_report(plan):
    """The report before moving a node: what gets copied, what it depends on, what Studio cannot know."""
    lines = [t("fmap.transfer_files", count=len(plan.files), target=f"src/{plan.target}/")]
    lines += [f"    {f}" for f in plan.files[:_MAX_LISTED]]
    if len(plan.files) > _MAX_LISTED:
        lines.append("    …")
    if plan.license_files:
        lines.append(t("fmap.transfer_license_files",
                       files=", ".join(f.rsplit("/", 1)[-1] for f in plan.license_files)))
    if plan.entry and plan.entry_copy != plan.entry:
        lines.append(t("fmap.transfer_entry_renamed", entry=plan.entry, copy=plan.entry_copy))
    lines.append("")
    if plan.deps:
        lines.append(t("fmap.transfer_deps", names=", ".join(plan.deps)))
    if plan.project_deps:
        lines.append(t("fmap.transfer_project_deps", names=", ".join(plan.project_deps)))
    if plan.declared_only:
        lines.append(t("fmap.transfer_declared_only", names=", ".join(plan.declared_only)))
    if plan.unknown_includes:
        lines.append(t("fmap.transfer_unknown", names=", ".join(plan.unknown_includes)))
    if plan.missing:
        lines.append(t("fmap.transfer_missing", items="; ".join(plan.missing[:5])))
    for note in plan.notes:
        lines.append(t(f"fmap.transfer_note_{note}"))
    if plan.entry:
        topics = ", ".join(f"{'→' if p['mode'] == 'pub' else '←'} {p['topic']}" for p in plan.ports)
        lines.append(t("fmap.transfer_ports", ports=topics or "—"))
        if plan.other_interfaces:
            lines.append(t("fmap.transfer_no_service_ports", count=plan.other_interfaces))
    return "\n".join(lines)


def batch_report(plans):
    if len(plans) == 1:
        return transfer_report(plans[0])
    return "\n\n".join(f"━━ {plan.node_name} ({plan.package})\n{transfer_report(plan)}" for plan in plans)


def license_report(plans):
    """(text, level): the licenses of the moved nodes' packages and of the project packages they depend on."""
    if not isinstance(plans, (list, tuple)):
        plans = [plans]
    own_packages = {plan.package for plan in plans}
    lines, shown = [], set()
    for plan in plans:
        own = plan.license
        if own.package in shown:
            continue
        shown.add(own.package)
        lines.append(t("fmap.license_own", package=own.package, license=own.shown or t("fmap.license_not_found")))
        if own.file:
            lines.append(t("fmap.license_file", file=own.file) + (f" ({own.file_id})" if own.file_id else ""))
        if own.notice:
            lines.append(t("fmap.license_notice", file=own.notice))
        lines += [t(f"fmap.license_problem_{problem}") for problem in own.problems]
    for plan in plans:
        for dep in plan.licenses[1:]:
            if dep.package in shown or dep.package in own_packages:
                continue
            shown.add(dep.package)
            problems = "".join(f" {t('fmap.license_short_' + p)}" for p in dep.problems)
            lines.append(t("fmap.license_dep", package=dep.package,
                           license=dep.shown or t("fmap.license_not_found")) + problems)
    lines.append(t("fmap.license_disclaimer"))
    levels = [plan.level for plan in plans]
    level = ct.DANGER if ct.DANGER in levels else ct.WARN if ct.WARN in levels else ct.OK
    return "\n".join(lines), level


class TransferDialog(SlideConfirmDialog):
    """What moving nodes takes and under which licenses; copying needs the slider.
    Several nodes may also be packed into one super node."""

    def __init__(self, plans, parent=None):
        plans = plans if isinstance(plans, (list, tuple)) else [plans]
        if len(plans) == 1:
            plan = plans[0]
            title = t("fmap.transfer_title", name=plan.node_name)
            text = t("fmap.transfer_text", name=plan.node_name, package=plan.package, language=plan.language)
        else:
            title = t("fmap.transfer_title_many", count=len(plans))
            text = t("fmap.transfer_text_many", count=len(plans), names=", ".join(p.node_name for p in plans))
        super().__init__(title, text, t("fmap.transfer_hint"), parent)
        self.setMinimumWidth(640)
        self.chk_group = QtWidgets.QCheckBox(t("fmap.transfer_group"))
        self.chk_group.setToolTip(t("fmap.transfer_group_tip"))
        self.chk_group.setVisible(len(plans) > 1)
        self.report = QtWidgets.QPlainTextEdit(batch_report(plans))
        self.report.setReadOnly(True)
        self.report.setMinimumHeight(220)
        text, self.level = license_report(plans)
        color = _LEVEL_COLORS[self.level]
        self.lbl_license = QtWidgets.QLabel(text)
        self.lbl_license.setWordWrap(True)
        self.lbl_license.setStyleSheet(f"color: {color}; border: 1px solid {color}; padding: 6px;")
        layout = self.layout()
        layout.insertWidget(1, self.report, 1)
        layout.insertWidget(2, self.lbl_license)
        layout.insertWidget(3, self.chk_group)


def _digest(path):
    with open(path, "rb") as f:
        return hashlib.sha1(f.read()).hexdigest()


class ForeignMapWindow(QtWidgets.QMainWindow):
    log = QtCore.Signal(str)

    # nodes were copied into this Studio project: (project, {"nodes": [...], "group": name or ""})
    transferred = QtCore.Signal(str, object)

    def __init__(self, path, parent=None, target=None):
        """target: () -> (Studio project folder, its languages) or None: where a node can be moved."""
        super().__init__(parent)
        self._target = target
        _KEEP_ALIVE.append(self)
        self.resize(1400, 850)
        self.root = os.path.abspath(path)
        self.origin = fp.copy_origin(self.root) or self.root
        self.mode = COPY if fp.copy_origin(self.root) else READ_ONLY
        self.map = None
        self._tasks = TaskHost()
        self._nodes = {}                  # file relative to root -> graph node
        self._positions = {}              # kept across rescans: the user may have moved nodes
        self._current = None              # file open in the editor, relative to root
        self._file_state = None           # (encoding, crlf, digest) of that file
        self._loading = False
        self._loaded_text = ""            # the text as shown after loading; a difference from it is an edit
        self._dirty = False
        self._live = {}                   # launch file -> what was seen when it really ran
        self._live_run = None             # the run in progress
        self._live_settings = {}          # launch file -> (arguments as typed, fake transforms)
        self._build()
        self._update_mode()
        self.rescan()

    # ---------- layout ----------

    def _build(self):
        self.graph = NodeGraph()
        self.graph.set_acyclic(False)
        self.graph.register_node(ForeignMapNode)
        self.graph.node_double_clicked.connect(self.open_node)
        self.graph.node_selection_changed.connect(self._update_transfer_button)

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        bar = QtWidgets.QHBoxLayout()
        self.lbl_mode = QtWidgets.QLabel()
        self.lbl_mode.setWordWrap(True)
        bar.addWidget(self.lbl_mode, 1)
        self.cmb_launch = QtWidgets.QComboBox()
        self.cmb_launch.setToolTip(t("fmap.launch_tip"))
        self.cmb_launch.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.cmb_launch.setMinimumContentsLength(24)
        self.cmb_launch.addItem(t("fmap.launch_all"), "")
        self.cmb_launch.currentIndexChanged.connect(self._on_filter_changed)
        bar.addWidget(self.cmb_launch)
        self.btn_live = QtWidgets.QPushButton(t("fmap.live"))
        self.btn_live.setToolTip(t("fmap.live_tip"))
        self.btn_live.setEnabled(False)
        self.btn_live.clicked.connect(self.toggle_live)
        bar.addWidget(self.btn_live)
        self.btn_live_clean = QtWidgets.QPushButton(t("fmap.live_clean"))
        self.btn_live_clean.setToolTip(t("fmap.live_clean_tip"))
        self.btn_live_clean.clicked.connect(self.remove_live_builds)
        bar.addWidget(self.btn_live_clean)
        self.chk_hide_tests = QtWidgets.QCheckBox(t("fmap.hide_tests"))
        self.chk_hide_tests.setToolTip(t("fmap.hide_tests_tip"))
        self.chk_hide_tests.toggled.connect(self._on_filter_changed)
        bar.addWidget(self.chk_hide_tests)
        self.chk_only_processes = QtWidgets.QCheckBox(t("fmap.only_processes"))
        self.chk_only_processes.setToolTip(t("fmap.only_processes_tip"))
        self.chk_only_processes.toggled.connect(self._on_filter_changed)
        bar.addWidget(self.chk_only_processes)
        self.chk_hide_lifecycle = QtWidgets.QCheckBox(t("fmap.hide_lifecycle"))
        self.chk_hide_lifecycle.setToolTip(t("fmap.hide_lifecycle_tip"))
        self.chk_hide_lifecycle.toggled.connect(self._on_filter_changed)
        bar.addWidget(self.chk_hide_lifecycle)
        self.chk_only_linked = QtWidgets.QCheckBox(t("fmap.only_linked"))
        self.chk_only_linked.setToolTip(t("fmap.only_linked_tip"))
        self.chk_only_linked.toggled.connect(self._on_filter_changed)
        bar.addWidget(self.chk_only_linked)
        self.btn_arrange = QtWidgets.QPushButton(t("fmap.arrange"))
        self.btn_arrange.clicked.connect(self.arrange)
        bar.addWidget(self.btn_arrange)
        self.btn_rescan = QtWidgets.QPushButton(t("fmap.rescan"))
        self.btn_rescan.clicked.connect(self.rescan)
        bar.addWidget(self.btn_rescan)
        layout.addLayout(bar)

        split = QtWidgets.QSplitter()
        split.addWidget(self.graph.widget)
        side = QtWidgets.QWidget()
        side_layout = QtWidgets.QVBoxLayout(side)
        side_layout.setContentsMargins(0, 0, 0, 0)
        self.lbl_file = QtWidgets.QLabel(t("fmap.pick_node"))
        self.lbl_file.setWordWrap(True)
        side_layout.addWidget(self.lbl_file)
        self.editor = CodeEditor(mode="plain")
        self.editor.setReadOnly(True)
        self.editor.textChanged.connect(self._on_text_changed)
        self.editor.installEventFilter(self)
        side_layout.addWidget(self.editor, 1)
        buttons = QtWidgets.QHBoxLayout()
        self.btn_edit = QtWidgets.QPushButton(t("fmap.edit"))
        self.btn_edit.clicked.connect(self.request_edit)
        buttons.addWidget(self.btn_edit)
        self.btn_save = QtWidgets.QPushButton(t("fmap.save"))
        self.btn_save.clicked.connect(self.save_file)
        buttons.addWidget(self.btn_save)
        self.btn_transfer = QtWidgets.QPushButton(t("fmap.transfer"))
        self.btn_transfer.setToolTip(t("fmap.transfer_tip"))
        self.btn_transfer.setEnabled(False)
        self.btn_transfer.clicked.connect(self.transfer_node)
        buttons.addWidget(self.btn_transfer)
        side_layout.addLayout(buttons)
        split.addWidget(side)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        layout.addWidget(split, 1)

        self.lbl_summary = QtWidgets.QLabel()
        self.lbl_summary.setWordWrap(True)
        layout.addWidget(self.lbl_summary)
        self.setCentralWidget(central)

    def _update_mode(self):
        editable = self.mode != READ_ONLY
        text = {READ_ONLY: t("fmap.mode_read_only", path=self.root),
                COPY: t("fmap.mode_copy", path=self.root, origin=self.origin),
                ORIGINAL: t("fmap.mode_original", path=self.root)}[self.mode]
        self.lbl_mode.setText(text)
        color = {READ_ONLY: "#aaa", COPY: "#7fd18b", ORIGINAL: "#e0a040"}[self.mode]
        self.lbl_mode.setStyleSheet(f"color: {color};")
        self.setWindowTitle(t("fmap.title", name=os.path.basename(self.origin.rstrip("/\\"))))
        self.btn_edit.setVisible(not editable)
        self.btn_save.setVisible(editable)
        self.editor.setReadOnly(not editable)
        self.btn_save.setEnabled(editable and self._dirty)

    # ---------- the map ----------

    def rescan(self):
        if not self._confirm_discard():
            return
        self.btn_rescan.setEnabled(False)
        self.lbl_summary.setText(t("fmap.scanning"))
        root = self.root
        self._tasks.start(lambda emit: fp.scan_project(root), on_done=self._on_scanned,
                          on_fail=self._on_scan_failed, parent=self)

    def _on_scan_failed(self, error):
        self.btn_rescan.setEnabled(True)
        self.lbl_summary.setText(t("fmap.scan_failed", error=error))
        self.log.emit(t("fmap.scan_failed", error=error))

    def _on_scanned(self, result):
        self.btn_rescan.setEnabled(True)
        self.map = result
        self._fill_launches(result)
        self._keep_positions()
        first_time = not self._positions
        shown = self._shown()
        self._rebuild(shown)
        if first_time:
            self.arrange()
        self._show_summary(shown)
        reopen = self._current
        if reopen:
            if os.path.isfile(os.path.join(self.root, reopen)):
                self._open_file(reopen)
            else:
                self._close_file()

    def _fill_launches(self, result):
        """Keeps the choice across rescans, if that file still describes nodes."""
        chosen = self.cmb_launch.currentData()
        blocked = self.cmb_launch.blockSignals(True)
        self.cmb_launch.clear()
        self.cmb_launch.addItem(t("fmap.launch_all"), "")
        for rel in sorted(result.launches, key=lambda f: f.rsplit("/", 1)[-1].lower()):
            self.cmb_launch.addItem(rel.rsplit("/", 1)[-1], rel)
            self.cmb_launch.setItemData(self.cmb_launch.count() - 1, rel, QtCore.Qt.ToolTipRole)
        self.cmb_launch.setCurrentIndex(max(0, self.cmb_launch.findData(chosen)))
        self.cmb_launch.blockSignals(blocked)
        self._update_live_button()

    def _filtered(self):
        """(the map to show, [(summary key, nodes hidden)]). only_linked goes last: a node wired only to a
        hidden test or plugin has no wires left and counts as not linked."""
        launch = self.cmb_launch.currentData()
        current, hidden = fp.apply_launch(self.map, launch) if launch else self.map, []
        if launch in self._live:
            current = live_graph.merge_live(current, self._live[launch])
        nodes, wires = (lambda m: len(m.nodes)), (lambda m: len(m.links))
        for box, keep, key, count in (
                (self.chk_hide_tests, fp.without_tests, "fmap.tests_hidden", nodes),
                (self.chk_only_processes, fp.only_processes, "fmap.non_processes_hidden", nodes),
                (self.chk_hide_lifecycle, fp.without_lifecycle_management, "fmap.lifecycle_hidden", wires),
                (self.chk_only_linked, fp.only_linked, "fmap.lonely_hidden", nodes)):
            if box.isChecked():
                filtered = keep(current)
                hidden.append((key, count(current) - count(filtered)))
                current = filtered
        return current, hidden

    def _shown(self):
        return self._filtered()[0]

    def _on_filter_changed(self, _checked):
        """A file open in the editor stays open, even if its node is now hidden."""
        self._update_live_button()
        if self.map is None:
            return
        shown = self._shown()
        self._rebuild(shown)
        self.arrange()                # the gaps left by hidden nodes would stay otherwise
        self._show_summary(shown)

    def _keep_positions(self):
        for file_id, node in self._nodes.items():
            self._positions[file_id] = node.pos()

    def _set_ports_locked(self, locked):
        for node in self._nodes.values():
            for port in node.input_ports() + node.output_ports():
                port.set_locked(locked, connected_ports=False, push_undo=False)

    def _rebuild(self, result):
        self._set_ports_locked(False)     # clear_session refuses to disconnect a locked port
        self.graph.clear_session()
        self._nodes = {}
        several_packages = len(result.packages) > 1
        for item in result.nodes:
            title = f"{item.name} [{item.package}]" if several_packages and item.package else item.name
            color = _ROLE_COLORS.get(item.role) or _NODE_COLORS.get(item.language)
            node =self.graph.create_node(_NODE_TYPE, name=title, color=color,
                                          pos=self._positions.get(item.id, [0, 0]), push_undo=False)
            for endpoint in item.endpoints:
                color = _PORT_COLORS[endpoint.kind] if endpoint.resolved else _UNRESOLVED_COLOR
                if endpoint.live:
                    color = _LIVE_COLOR
                if endpoint.kind in fp.OUTPUT_KINDS:
                    if endpoint.port not in node.outputs():
                        node.add_output(endpoint.port, multi_output=True, color=color)
                elif endpoint.port not in node.inputs():
                    node.add_input(endpoint.port, multi_input=True, color=color)
            node.view.setToolTip(self._tooltip(item))
            self._nodes[item.id] = node
        for link in result.links:
            source = self._nodes[link.out_node].get_output(link.out_port)
            target = self._nodes[link.in_node].get_input(link.in_port)
            if source is not None and target is not None:
                source.connect_to(target, push_undo=False)
                if link.live:
                    self._mark_live_wire(source, target)
        # the wires show what the code says; they are not an editing tool in this window
        self._set_ports_locked(True)
        self.graph.clear_undo_stack()

    @staticmethod
    def _mark_live_wire(source, target):
        """The wire and not its ports: NodeGraphQt paints every connected port the same, whatever its color."""
        for pipe in target.view.connected_pipes:
            if pipe.output_port is source.view:
                pipe.color = _LIVE_COLOR
                pipe.reset()

    def _tooltip(self, item):
        lines = [item.file]
        if item.role == fp.ROLE_PLUGIN:
            lines.append(t("fmap.tip_plugin"))
        elif item.role == fp.ROLE_HELPER:
            lines.append(t("fmap.tip_helper"))
        elif item.role == fp.ROLE_LIVE:
            lines = [t("fmap.tip_live_node")]
        if item.executable:
            lines.append(t("fmap.tip_executable", name=item.executable))
        for endpoint in item.endpoints:
            where = f":{endpoint.line}" if endpoint.line else ""
            state = "" if endpoint.resolved else " " + t("fmap.tip_unresolved")
            if endpoint.live and endpoint.original:
                state += " " + t("fmap.tip_live_resolved", code=endpoint.original)
            elif endpoint.original:
                state += " " + t("fmap.tip_remapped", name=endpoint.original)
            elif endpoint.live:
                state += " " + t("fmap.tip_live_port")
            lines.append(f"{endpoint.kind} {endpoint.name} {endpoint.msg_type} {where}{state}")
        return "\n".join(lines)

    def _show_summary(self, result):
        unresolved = sum(not e.resolved for n in result.nodes for e in n.endpoints)
        parts = [t("fmap.summary", packages=len(result.packages), nodes=len(result.nodes),
                   links=len(result.links), unresolved=unresolved)]
        if not result.nodes:
            parts = [t("fmap.no_nodes")]
        for key, count in self._filtered()[1]:
            if count:
                parts.append(t(key, count=count))
        if result.launchers:
            parts.append(t("fmap.launchers_skipped", count=len(result.launchers)))
        if result.launch_file:
            parts.append(t("fmap.launch_applied", file=result.launch_file.rsplit("/", 1)[-1]))
            if result.launch_missing:
                parts.append(t("fmap.launch_missing", count=len(result.launch_missing),
                               names=", ".join(result.launch_missing[:5])))
            if result.launch_unknown:
                parts.append(t("fmap.launch_unknown", count=result.launch_unknown))
        elif result.remapping_files:
            parts.append(t("fmap.remaps_ignored", count=len(result.remapping_files)))
        if result.live_file:
            if result.live_seen:
                parts.append(t("fmap.live_applied", seen=result.live_seen, links=result.live_new_links))
            elif result.live_missing_args:
                parts.append(t("fmap.live_missing_args", names=", ".join(result.live_missing_args)))
            else:
                parts.append(t("fmap.live_nothing_seen"))
            if result.live_error_count and not result.live_missing_args:
                parts.append(t("fmap.live_errors", count=result.live_error_count, first=result.live_first_error))
            if result.live_fake_tf:
                parts.append(t("fmap.live_fake_tf_note"))
            if result.live_deps_failed:
                parts.append(t("fmap.live_deps_failed"))
            if result.live_external:
                parts.append(t("fmap.live_external", count=len(result.live_external),
                               names=", ".join(result.live_external[:5])))
            if result.live_seen and result.live_not_seen:
                parts.append(t("fmap.live_not_seen", count=len(result.live_not_seen),
                               names=", ".join(result.live_not_seen[:5])))
            if result.live_not_built:
                parts.append(t("fmap.live_not_built", count=len(result.live_not_built),
                               names=", ".join(result.live_not_built[:5])))
        if result.unreadable:
            parts.append(t("fmap.unreadable", count=len(result.unreadable),
                           files=", ".join(result.unreadable[:5])))
        self.lbl_summary.setText("  ·  ".join(parts))

    def arrange(self):
        if self.map is None:
            return
        # the real sizes: a long topic name makes a node wider than any fixed column
        positions = graph_layout.layered(list(self._nodes), [(l.out_node, l.in_node) for l in self._shown().links],
                                         {i: node.view.height for i, node in self._nodes.items()},
                                         {i: node.view.width for i, node in self._nodes.items()})
        for file_id, (x, y) in positions.items():
            self._nodes[file_id].set_pos(x, y)
        self.graph.clear_undo_stack()
        self.graph.clear_selection()
        self.graph.fit_to_selection()   # with nothing selected this frames the whole map

    # ---------- the live graph ----------

    def _update_live_button(self):
        running = self._live_run is not None
        self.btn_live.setText(t("fmap.live_stop") if running else t("fmap.live"))
        self.btn_live.setEnabled(running or bool(self.cmb_launch.currentData()))
        self.btn_live_clean.setEnabled(not running)

    def toggle_live(self):
        if self._live_run is not None:
            self._stop_live()
            return
        launch = self.cmb_launch.currentData()
        settings = self._confirm_live(launch) if launch else None
        if not settings:
            return
        launch_args, fake_tf = settings
        run = self._live_run = live_graph.LiveRun(self.root, launch, launch_args=launch_args, fake_tf=fake_tf)
        self._update_live_button()
        self.lbl_summary.setText(t("fmap.live_running", file=launch.rsplit("/", 1)[-1]))

        def work(emit):
            try:
                return run.run(emit)
            except live_graph.LiveError as e:
                return e

        self._tasks.start(work, on_done=self._on_live_done, on_fail=self._on_live_crashed,
                          on_line=self.log.emit, parent=self)

    def _confirm_live(self, launch):
        """(launch arguments, fake transforms), or None if the user did not agree. Remembered per launch file."""
        text, fake_tf = self._live_settings.get(launch, ("", False))
        dialog = LiveRunDialog(t("fmap.live_title"), t("fmap.live_text", file=launch, path=self.root),
                               t("fmap.live_slide"), text, fake_tf, self, root=self.root)
        if dialog.exec() != QtWidgets.QDialog.Accepted:
            return None
        self._live_settings[launch] = (dialog.ed_args.text(), dialog.chk_fake_tf.isChecked())
        return dialog.launch_args, dialog.chk_fake_tf.isChecked()

    def _stop_live(self):
        """`docker rm` can take seconds, and a hung engine much longer: not on the UI thread."""
        run = self._live_run
        if run is not None:
            self.btn_live.setEnabled(False)
            threading.Thread(target=run.stop, name="live-stop", daemon=True).start()

    def _on_live_done(self, result):
        self._live_run = None
        self._update_live_button()
        if isinstance(result, live_graph.LiveError):
            self._show_live_error(t(f"fmap.live_error_{result.code}", detail=result.detail))
            return
        for line in result.launch_errors + result.launch_log:
            self.log.emit(line)
        self._live[result.launch_file] = result
        self._on_filter_changed(None)

    def _on_live_crashed(self, error):
        self._live_run = None
        self._update_live_button()
        self._show_live_error(error)

    def remove_live_builds(self):
        answer = QtWidgets.QMessageBox.question(
            self, t("fmap.live_clean_title"), t("fmap.live_clean_text"),
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
        if answer != QtWidgets.QMessageBox.Yes:
            return
        self.btn_live_clean.setEnabled(False)

        def work(emit):
            try:
                return live_graph.remove_builds()
            except live_graph.LiveError as e:
                return e

        self._tasks.start(work, on_done=self._on_builds_removed, on_fail=self._on_clean_crashed, parent=self)

    def _on_builds_removed(self, result):
        self._update_live_button()
        if isinstance(result, live_graph.LiveError):
            self._show_live_error(t(f"fmap.live_error_{result.code}", detail=result.detail))
        else:
            self._show_live_error(t("fmap.live_cleaned", count=result))

    def _on_clean_crashed(self, error):
        self._update_live_button()
        self._show_live_error(error)

    def _show_live_error(self, text):
        self.lbl_summary.setText(text)
        self.log.emit(text)

    # ---------- code ----------

    def open_node(self, node):
        file_id = next((i for i, n in self._nodes.items() if n is node or n.id == node.id), None)
        if file_id is not None and file_id.startswith(fp.LIVE_ID_PREFIX):
            return                    # seen running, but this folder has no source for it
        if file_id is not None and self._confirm_discard():
            self._open_file(file_id)

    def _open_file(self, rel):
        full = os.path.join(self.root, rel)
        try:
            text, encoding, crlf = fp.read_source(full)
            digest = _digest(full)
        except OSError as e:
            self.log.emit(t("fmap.read_failed", file=rel, error=e))
            self._close_file()
            return
        self._current = rel
        self._file_state = (encoding, crlf, digest)
        self.editor.highlighter.setDocument(None)
        self.editor.highlighter = CodeHighlighter(self.editor.document(), mode_for_path(rel))
        self._loading = True
        self.editor.setPlainText(text)
        self._loaded_text = self.editor.toPlainText()
        self._loading = False
        self._set_dirty(False)
        self.lbl_file.setText(rel)
        self._update_transfer_button()

    def _current_node(self):
        if self.map is None or not self._current:
            return None
        return next((n for n in self.map.nodes if n.id == self._current and n.package), None)

    def _selected_nodes(self):
        """Map nodes selected on the canvas that have code in this folder."""
        if self.map is None:
            return []
        selected = {id(node.view) for node in self.graph.selected_nodes()}
        ids = [file_id for file_id, node in self._nodes.items() if id(node.view) in selected]
        by_id = {n.id: n for n in self.map.nodes if n.package}
        return [by_id[i] for i in ids if i in by_id]

    def _transfer_candidates(self):
        """The selected nodes, or the one open in the editor."""
        selected = self._selected_nodes()
        if selected:
            return selected
        node = self._current_node()
        return [node] if node is not None else []

    def _update_transfer_button(self, *_args):
        count = len(self._transfer_candidates())
        self.btn_transfer.setEnabled(count > 0)
        self.btn_transfer.setText(t("fmap.transfer_many", count=count) if count > 1 else t("fmap.transfer"))

    # ---------- moving a node into Studio ----------

    def transfer_node(self):
        nodes = self._transfer_candidates()
        if not nodes:
            return
        target = self._target() if self._target else None
        if not target:
            self._transfer_refused(t("fmap.transfer_no_project"))
            return
        project, languages = target
        foreign_language = next((n.language for n in nodes if n.language not in languages), None)
        if foreign_language:
            self._transfer_refused(t("fmap.transfer_language", language=foreign_language))
            return
        shown = self._shown()
        try:
            plans = [ct.plan_transfer(self.map, node.id, shown) for node in nodes]
        except (KeyError, ValueError, OSError) as e:
            self._transfer_refused(t("fmap.transfer_failed", error=e))
            return
        dialog = TransferDialog(plans, self)
        if dialog.exec() != QtWidgets.QDialog.Accepted:
            return
        replace = False
        clashes = sorted({rel for plan in plans for rel in ct.conflicts(project, plan)})
        if clashes:
            listed = "\n".join(clashes[:_MAX_LISTED]) + ("\n…" if len(clashes) > _MAX_LISTED else "")
            answer = QtWidgets.QMessageBox.question(
                self, t("fmap.transfer_conflict_title"),
                t("fmap.transfer_conflict_text", count=len(clashes), files=listed),
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No | QtWidgets.QMessageBox.Cancel,
                QtWidgets.QMessageBox.No)
            if answer == QtWidgets.QMessageBox.Cancel:
                return
            replace = answer == QtWidgets.QMessageBox.Yes
        moved = []
        for plan in plans:
            try:
                result = ct.apply_transfer(project, plan, replace=replace)
            except OSError as e:
                self._transfer_refused(t("fmap.transfer_failed", error=e))
                continue
            self._log_transfer(plan, result)
            if result.green:
                node = self._nodes.get(plan.node)
                moved.append({"entry": result.green[0], "language": plan.language, "ros_name": plan.ros_name,
                              "ports": plan.ports, "pos": list(node.pos()) if node is not None else [0, 0]})
        if len(plans) > 1:
            self.lbl_summary.setText(t("fmap.transfer_done_many", count=len(plans)))
        group = ""
        if dialog.chk_group.isChecked() and len(moved) > 1:
            packages = {plan.package for plan in plans}
            group = packages.pop() if len(packages) == 1 else os.path.basename(self.origin.rstrip("/\\"))
        self.transferred.emit(project, {"nodes": moved, "group": group})

    def _transfer_refused(self, text):
        self.lbl_summary.setText(text)
        self.log.emit(text)

    def _log_transfer(self, plan, result):
        done = t("fmap.transfer_done", name=plan.node_name, count=len(result.added) + len(result.replaced),
                 target=f"src/{plan.target}/", license=plan.license.shown or t("fmap.license_not_found"))
        lines = [done]
        for key, files in (("fmap.transfer_identical", result.identical), ("fmap.transfer_kept", result.kept)):
            if files:
                lines.append(t(key, count=len(files), files=", ".join(files[:5])))
        if result.green:
            lines.append(t("fmap.transfer_green", file=result.green[0]))
        elif "no_main" in plan.notes:
            lines.append(t("fmap.transfer_note_no_main"))
        if result.trash_dir:
            lines.append(t("fmap.transfer_trash", path=result.trash_dir))
        for rel, error in result.failed.items():
            lines.append(t("fmap.transfer_file_failed", file=rel, error=error))
        self.lbl_summary.setText(done)
        for line in lines:
            self.log.emit(line)

    def _close_file(self):
        self._current = None
        self._file_state = None
        self._loading = True
        self.editor.setPlainText("")
        self._loaded_text = ""
        self._loading = False
        self._set_dirty(False)
        self.lbl_file.setText(t("fmap.pick_node"))
        self._update_transfer_button()

    def _on_text_changed(self):
        # compares the text: the highlighter, started a moment after loading, also fires this signal
        if not self._loading and self._current:
            self._set_dirty(self.editor.toPlainText() != self._loaded_text)

    def _set_dirty(self, dirty):
        self._dirty = dirty
        self.btn_save.setEnabled(dirty and self.mode != READ_ONLY)

    def eventFilter(self, watched, event):
        # typing into the read-only code is an attempt to edit: this is when the question is asked
        if (watched is self.editor and self.mode == READ_ONLY and self._current
                and event.type() == QtCore.QEvent.KeyPress and event.text().isprintable() and event.text()
                and not event.modifiers() & (QtCore.Qt.ControlModifier | QtCore.Qt.AltModifier)):
            self.request_edit()
            return True
        return super().eventFilter(watched, event)

    def save_file(self):
        if self.mode == READ_ONLY or not self._current or not self._dirty:
            return False
        encoding, crlf, digest = self._file_state
        full = os.path.join(self.root, self._current)
        try:
            if os.path.exists(full) and _digest(full) != digest and not self._ask_overwrite_changed():
                return False
            fp.write_source(self.root, self._current, self.editor.toPlainText(), encoding, crlf)
        except (OSError, ValueError, UnicodeEncodeError) as e:
            self.log.emit(t("fmap.save_failed", file=self._current, error=e))
            QtWidgets.QMessageBox.warning(self, t("fmap.save_failed_title"),
                                          t("fmap.save_failed", file=self._current, error=e))
            return False
        self._file_state = (encoding, crlf, _digest(full))
        self._loaded_text = self.editor.toPlainText()
        self._set_dirty(False)
        self.log.emit(t("fmap.saved", file=full))
        self.rescan()                 # topics in the code may have changed
        return True

    def _ask_overwrite_changed(self):
        answer = QtWidgets.QMessageBox.question(
            self, t("fmap.changed_title"), t("fmap.changed_text", file=self._current),
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
        return answer == QtWidgets.QMessageBox.Yes

    # ---------- the original stays untouched ----------

    def request_edit(self):
        if self.mode != READ_ONLY:
            return
        choice = self._ask_edit_mode()
        if choice == COPY:
            self.start_copy()
        elif choice == ORIGINAL and self._confirm_original():
            self.mode = ORIGINAL
            self.log.emit(t("fmap.editing_original", path=self.root))
            self._update_mode()

    def _ask_edit_mode(self):
        box = QtWidgets.QMessageBox(self)
        box.setIcon(QtWidgets.QMessageBox.Information)
        box.setWindowTitle(t("fmap.guard_title"))
        existing = fp.find_copy(self.origin)
        box.setText(t("fmap.guard_text_existing", path=existing) if existing else t("fmap.guard_text"))
        copy_button = box.addButton(t("fmap.guard_open_copy") if existing else t("fmap.guard_copy"),
                                    QtWidgets.QMessageBox.AcceptRole)
        original_button = box.addButton(t("fmap.guard_original"), QtWidgets.QMessageBox.DestructiveRole)
        box.addButton(QtWidgets.QMessageBox.Cancel)
        box.setDefaultButton(copy_button)
        box.exec()
        clicked = box.clickedButton()
        return COPY if clicked is copy_button else ORIGINAL if clicked is original_button else None

    def _confirm_original(self):
        """With git the file can be restored: say so. Without it, the second question decides."""
        if fp.has_git(self.root):
            self.log.emit(t("fmap.git_found", path=self.root))
            return True
        return self._ask_really_original()

    def _ask_really_original(self):
        dialog = SlideConfirmDialog(t("fmap.no_git_title"), t("fmap.no_git_text", path=self.root),
                                    t("fmap.no_git_slide"), self)
        return dialog.exec() == QtWidgets.QDialog.Accepted

    def start_copy(self):
        self.btn_edit.setEnabled(False)
        self.lbl_summary.setText(t("fmap.copying"))
        origin = self.origin

        def work(emit):
            return fp.find_copy(origin) or fp.make_copy(origin)

        self._tasks.start(work, on_done=self._switch_to_copy, on_fail=self._on_copy_failed, parent=self)

    def _on_copy_failed(self, error):
        self.btn_edit.setEnabled(True)
        self.lbl_summary.setText(t("fmap.copy_failed", error=error))
        self.log.emit(t("fmap.copy_failed", error=error))

    def _switch_to_copy(self, path):
        self.btn_edit.setEnabled(True)
        self.root = path
        self.mode = COPY
        self.log.emit(t("fmap.copy_ready", path=path))
        self._update_mode()
        self.rescan()

    # ---------- closing ----------

    def _confirm_discard(self):
        if not self._dirty:
            return True
        answer = QtWidgets.QMessageBox.question(
            self, t("fmap.unsaved_title"), t("fmap.unsaved_text", file=self._current),
            QtWidgets.QMessageBox.Discard | QtWidgets.QMessageBox.Cancel, QtWidgets.QMessageBox.Cancel)
        if answer != QtWidgets.QMessageBox.Discard:
            return False
        self._set_dirty(False)
        return True

    def closeEvent(self, event):
        if not self._confirm_discard():
            event.ignore()
            return
        self._stop_live()
        self._tasks.wait_all(15000)
        QtWidgets.QApplication.processEvents()      # results of finished tasks arrive before the canvas goes
        self._set_ports_locked(False)
        self.graph.clear_session()
        self._nodes = {}
        self.map = None
        event.accept()
