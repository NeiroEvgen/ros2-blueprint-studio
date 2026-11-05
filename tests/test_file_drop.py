"""
Files dropped onto the canvas from outside: core.file_import and the window, with a real Qt drop event.
Qt offscreen; Explorer itself is not involved.
"""
import os

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
QtWidgets = pytest.importorskip("PySide6.QtWidgets")
from PySide6 import QtCore, QtGui  # noqa: E402

from core import build_marks as bm  # noqa: E402
from core import file_import as fi  # noqa: E402

CPP = "#include <cstdio>\nint main() { return 0; }\n"
HELPER = "// Комментарий\ndouble twice(double x) { return x * 2; }\n"


@pytest.fixture
def project(tmp_path):
    root = tmp_path / "proj"
    (root / "src" / "cpp").mkdir(parents=True)
    (root / "src" / "python").mkdir()
    (root / "src" / "launch").mkdir()
    (root / ".blueprint").mkdir()
    return root


@pytest.fixture
def outside(tmp_path):
    d = tmp_path / "Desktop"
    d.mkdir()
    return d


def do_import(project, paths, replace=False, languages=("cpp", "python")):
    plan = fi.plan_import(str(project), [str(p) for p in paths], languages)
    return plan, fi.apply_import(str(project), plan, replace=replace)


class TestWhereFilesGo:
    @pytest.mark.parametrize("name, rel", [
        ("a.cpp", "cpp/a.cpp"), ("a.CC", "cpp/a.CC"), ("a.hpp", "cpp/a.hpp"), ("a.h", "cpp/a.h"),
        ("a.py", "python/a.py"), ("a.launch.py", "launch/a.launch.py"),
        ("robot.urdf", "robot.urdf"), ("notes.txt", "notes.txt"),
    ])
    def test_destination(self, name, rel):
        assert fi.destination(name) == rel

    def test_text_file_is_copied_and_marked_green(self, project, outside):
        f = outside / "talker.cpp"
        f.write_text(CPP, encoding="utf-8")
        _, res = do_import(project, [f])
        assert res.added == ["cpp/talker.cpp"] and res.green == ["cpp/talker.cpp"]
        assert (project / "src/cpp/talker.cpp").read_text(encoding="utf-8") == CPP
        assert bm.load(str(project))["cpp/talker.cpp"] == bm.GREEN
        assert f.exists()                                   # the original stays where it was

    def test_binary_file_is_copied_without_a_node(self, project, outside):
        f = outside / "logo.png"
        f.write_bytes(b"\x89PNG\0\0\xff")
        _, res = do_import(project, [f])
        assert res.added == ["logo.png"] and res.green == []
        assert (project / "src/logo.png").read_bytes() == b"\x89PNG\0\0\xff"

    def test_huge_text_file_gets_no_node(self, project, outside):
        f = outside / "table.csv"
        f.write_text("x" * (fi.MAX_NODE_BYTES + 1), encoding="utf-8")
        _, res = do_import(project, [f])
        assert res.added == ["table.csv"] and res.green == []


class TestFolders:
    def test_folder_is_copied_and_marked_yellow(self, project, outside):
        lib = outside / "mathlib"
        (lib / "sub").mkdir(parents=True)
        (lib / "solver.cpp").write_text(HELPER, encoding="utf-8")
        (lib / "sub" / "solver.h").write_text("#pragma once\n", encoding="utf-8")
        (lib / ".git").mkdir()
        (lib / ".git" / "config").write_text("x", encoding="utf-8")
        (lib / "__pycache__").mkdir()
        (lib / "__pycache__" / "a.pyc").write_bytes(b"\0")
        _, res = do_import(project, [lib])
        assert sorted(res.added) == ["mathlib/solver.cpp", "mathlib/sub/solver.h"]
        assert res.green == []                              # no node per file of a library
        assert bm.load(str(project)) == {"mathlib": bm.YELLOW}
        assert not (project / "src/mathlib/.git").exists()

    @pytest.mark.parametrize("name", ["cpp", "python", "launch"])
    def test_folder_named_like_a_studio_folder_is_refused(self, project, outside, name):
        d = outside / name
        d.mkdir()
        (d / "x.cpp").write_text(CPP, encoding="utf-8")
        plan, res = do_import(project, [d])
        assert plan.refused == [str(d)] and not res.added and bm.load(str(project)) == {}

    def test_project_itself_is_refused(self, project):
        plan, res = do_import(project, [project, project / "src", project.parent])
        assert len(plan.refused) == 3 and not res.added


class TestConflicts:
    def _existing(self, project, outside):
        (project / "src/cpp/a.cpp").write_text("// old\n", encoding="utf-8")
        f = outside / "a.cpp"
        f.write_text(CPP, encoding="utf-8")
        return f

    def test_keep_leaves_the_project_file(self, project, outside):
        plan, res = do_import(project, [self._existing(project, outside)])
        assert [i.rel for i in plan.conflicts] == ["cpp/a.cpp"]
        assert res.kept == ["cpp/a.cpp"] and not res.green
        assert (project / "src/cpp/a.cpp").read_text(encoding="utf-8") == "// old\n"

    def test_replace_moves_the_old_file_to_trash(self, project, outside):
        _, res = do_import(project, [self._existing(project, outside)], replace=True)
        assert res.replaced == ["cpp/a.cpp"]
        assert (project / "src/cpp/a.cpp").read_text(encoding="utf-8") == CPP
        assert open(os.path.join(res.trash_dir, "cpp", "a.cpp"), encoding="utf-8").read() == "// old\n"

    def test_identical_file_is_not_a_conflict(self, project, outside):
        (project / "src/cpp/a.cpp").write_bytes(CPP.encode())
        f = outside / "a.cpp"
        f.write_bytes(CPP.encode())
        plan, res = do_import(project, [f])
        assert not plan.conflicts and res.identical == ["cpp/a.cpp"] and res.green == ["cpp/a.cpp"]

    def test_two_dropped_files_with_one_name(self, project, outside):
        (outside / "one").mkdir()
        (outside / "two").mkdir()
        a, b = outside / "one" / "a.cpp", outside / "two" / "a.cpp"
        a.write_text("// one\n", encoding="utf-8")
        b.write_text("// two\n", encoding="utf-8")
        plan, res = do_import(project, [a, b])
        assert res.added == ["cpp/a.cpp"] and plan.rejected_names == ["cpp/a.cpp"]
        assert (project / "src/cpp/a.cpp").read_text(encoding="utf-8") == "// one\n"


class TestFilesThatWouldBreakTheBuild:
    def test_cp1251_source_becomes_utf8_in_the_copy_only(self, project, outside):
        f = outside / "ru.cpp"
        f.write_bytes(HELPER.encode("cp1251"))
        _, res = do_import(project, [f])
        assert res.converted == ["cpp/ru.cpp"] and res.green == ["cpp/ru.cpp"]
        assert (project / "src/cpp/ru.cpp").read_text(encoding="utf-8") == HELPER
        assert f.read_bytes() == HELPER.encode("cp1251")

    def test_utf16_source_becomes_utf8(self, project, outside):
        f = outside / "w.cpp"
        f.write_bytes(HELPER.encode("utf-16"))
        _, res = do_import(project, [f])
        assert res.converted == ["cpp/w.cpp"]
        assert (project / "src/cpp/w.cpp").read_text(encoding="utf-8") == HELPER

    @pytest.mark.parametrize("name", ["my node.cpp", "узел.cpp", "my node.py"])
    def test_code_name_unusable_for_cmake_is_rejected(self, project, outside, name):
        f = outside / name
        f.write_text(CPP, encoding="utf-8")
        plan, res = do_import(project, [f])
        assert len(plan.rejected_names) == 1 and not res.added

    def test_other_files_may_have_any_name(self, project, outside):
        f = outside / "мои заметки.txt"
        f.write_text("x", encoding="utf-8")
        _, res = do_import(project, [f])
        assert res.added == ["мои заметки.txt"]

    def test_code_of_another_language_is_reported(self, project, outside):
        f = outside / "a.cpp"
        f.write_text(CPP, encoding="utf-8")
        plan, _ = do_import(project, [f], languages=("python",))
        assert plan.foreign == ["cpp/a.cpp"]


class TestFileAlreadyInProject:
    def test_file_under_src_only_gets_a_mark(self, project):
        f = project / "src" / "cpp" / "here.cpp"
        f.write_text(CPP, encoding="utf-8")
        _, res = do_import(project, [f])
        assert not res.added and res.green == ["cpp/here.cpp"]

    def test_folder_mark_does_not_downgrade_green(self, project):
        d = project / "src" / "lib"
        d.mkdir()
        bm.set_mark(str(project), "lib", bm.GREEN)
        do_import(project, [d])
        assert bm.load(str(project))["lib"] == bm.GREEN


# ---------- the window, through a real Qt drop event ----------

@pytest.fixture(scope="module")
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


@pytest.fixture(params=[False, True], ids=["two_tabs", "single_canvas"])
def win(app, request, tmp_path):
    from core import settings
    from core.workspace_manager import WorkspaceManager
    from ui import main_window as mw
    settings.set("single_canvas", request.param)
    w = mw.RosVisualRunner()
    root = tmp_path / "ws_proj"
    (root / "src" / "cpp").mkdir(parents=True)
    (root / "src" / "python").mkdir()
    (root / "src" / "launch").mkdir()
    (root / ".blueprint").mkdir()
    (root / "project_config.json").write_text('{"type": "mixed"}', encoding="utf-8")
    assert WorkspaceManager.get_project_type(str(root)) == "mixed"
    w.current_project_path = str(root)
    yield w, root
    w._mark_clean()
    w.close()
    w.deleteLater()


def drop(viewport, paths, pos=QtCore.QPointF(50, 60)):
    mime = QtCore.QMimeData()
    mime.setUrls([QtCore.QUrl.fromLocalFile(str(p)) for p in paths])
    buttons, mods = QtCore.Qt.LeftButton, QtCore.Qt.NoModifier
    enter = QtGui.QDragEnterEvent(pos.toPoint(), QtCore.Qt.CopyAction, mime, buttons, mods)
    QtWidgets.QApplication.sendEvent(viewport, enter)
    assert enter.isAccepted()
    move = QtGui.QDragMoveEvent(pos.toPoint(), QtCore.Qt.CopyAction, mime, buttons, mods)
    QtWidgets.QApplication.sendEvent(viewport, move)
    assert move.isAccepted()
    event = QtGui.QDropEvent(pos, QtCore.Qt.CopyAction, mime, buttons, mods)
    QtWidgets.QApplication.sendEvent(viewport, event)
    assert event.isAccepted()


def logged(w):
    return w.ui.console_sys.toPlainText()


def test_dropped_cpp_is_a_node_at_the_drop_point_and_gets_built(win, outside):
    w, root = win
    f = outside / "dropped.cpp"
    f.write_text(CPP, encoding="utf-8")
    viewer = w.graph_cpp.viewer()
    drop(viewer.viewport(), [f])

    assert (root / "src/cpp/dropped.cpp").exists()
    nodes = [n for n in w.graph_cpp.all_nodes() if n.has_property("bound_file")
             and n.get_property("bound_file") == "cpp/dropped.cpp"]
    assert len(nodes) == 1
    expected = viewer.mapToScene(QtCore.QPoint(50, 60))
    assert nodes[0].pos() == [expected.x(), expected.y()]
    assert "dropped.cpp" in logged(w)
    assert w._has_unsaved_changes()

    ok, _ = w._save_now()
    assert ok
    assert "add_executable(dropped cpp/dropped.cpp)" in (root / "src/CMakeLists.txt").read_text(encoding="utf-8")
    assert CPP in (root / "src/cpp/dropped.cpp").read_text(encoding="utf-8")


def test_cp1251_source_does_not_break_save(win, outside):
    w, root = win
    f = outside / "ru.cpp"
    f.write_bytes((HELPER + CPP).encode("cp1251"))
    drop(w.graph_cpp.viewer().viewport(), [f])
    assert w._save_now()[0]
    assert "ru.cpp" in (root / "src/CMakeLists.txt").read_text(encoding="utf-8")


def test_dropped_python_file_is_a_node_and_reaches_launch(win, outside):
    w, root = win
    f = outside / "listener.py"
    f.write_text("print('hi')\n", encoding="utf-8")
    drop(w.graph_py.viewer().viewport(), [f])
    assert w._save_now()[0]
    assert "listener.py" in (root / "src/launch/project_launch.py").read_text(encoding="utf-8")
    assert (root / "src/python/listener.py").read_text(encoding="utf-8") == "print('hi')\n"


def test_dropped_folder_adds_no_nodes_but_is_built(win, outside):
    w, root = win
    lib = outside / "mathlib"
    lib.mkdir()
    (lib / "solver.cpp").write_text(HELPER, encoding="utf-8")
    (lib / "solver.h").write_text("#pragma once\n", encoding="utf-8")
    main = outside / "user.cpp"
    main.write_text(CPP, encoding="utf-8")
    drop(w.graph_cpp.viewer().viewport(), [lib, main])
    bound = {n.get_property("bound_file") for g in w.graphs.all() for n in g.all_nodes()
             if n.has_property("bound_file")}
    assert bound == {"cpp/user.cpp"}
    assert w._save_now()[0]
    cmake = (root / "src/CMakeLists.txt").read_text(encoding="utf-8")
    assert "mathlib/solver.cpp" in cmake and "mathlib" in cmake


def test_second_drop_of_one_file_makes_no_second_node(win, outside):
    w, _ = win
    f = outside / "a.cpp"
    f.write_text(CPP, encoding="utf-8")
    for _ in range(2):
        drop(w.graph_cpp.viewer().viewport(), [f])
    nodes = [n for g in w.graphs.all() for n in g.all_nodes() if n.has_property("bound_file")]
    assert len(nodes) == 1


@pytest.mark.parametrize("answer, content", [
    (QtWidgets.QMessageBox.Yes, CPP), (QtWidgets.QMessageBox.No, "// old\n"),
    (QtWidgets.QMessageBox.Cancel, "// old\n"),
])
def test_conflict_dialog_decides(win, outside, monkeypatch, answer, content):
    w, root = win
    (root / "src/cpp/a.cpp").write_text("// old\n", encoding="utf-8")
    f = outside / "a.cpp"
    f.write_text(CPP, encoding="utf-8")
    monkeypatch.setattr(QtWidgets.QMessageBox, "question", lambda *a, **k: answer)
    drop(w.graph_cpp.viewer().viewport(), [f])
    assert (root / "src/cpp/a.cpp").read_text(encoding="utf-8") == content


def test_drop_without_project_only_logs(app, outside):
    from ui import main_window as mw
    w = mw.RosVisualRunner()
    try:
        f = outside / "a.cpp"
        f.write_text(CPP, encoding="utf-8")
        drop(w.graph_cpp.viewer().viewport(), [f])
        assert "Open a project first" in logged(w)
        assert not w.graph_cpp.all_nodes()
    finally:
        w.close()
        w.deleteLater()


def test_palette_drop_still_creates_a_node(win):
    w, _ = win
    graph = w.graph_cpp
    before = len(graph.all_nodes())
    mime = QtCore.QMimeData()
    mime.setText("ros.cpp.CppCustomNode")
    buttons, mods = QtCore.Qt.LeftButton, QtCore.Qt.NoModifier
    viewport = graph.viewer().viewport()
    # Qt delivers a Drop only to the widget that accepted DragEnter, so this follows the real order
    QtWidgets.QApplication.sendEvent(
        viewport, QtGui.QDragEnterEvent(QtCore.QPoint(10, 10), QtCore.Qt.CopyAction, mime, buttons, mods))
    QtWidgets.QApplication.sendEvent(
        viewport, QtGui.QDropEvent(QtCore.QPointF(10, 10), QtCore.Qt.CopyAction, mime, buttons, mods))
    assert len(graph.all_nodes()) == before + 1
