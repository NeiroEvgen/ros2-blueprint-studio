"""
The map of someone else's project: the scan, the layout, and the rule that the original stays untouched.
Qt offscreen; no ROS needed: the sample projects are only read.
"""
import hashlib
import os
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from core import foreign_project as fp  # noqa: E402
from core import graph_layout  # noqa: E402
from core.i18n import t  # noqa: E402
from core.workspace_manager import WorkspaceManager  # noqa: E402

PACKAGE_XML = "<package format='3'><name>{}</name></package>"
TALKER_PY = """
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TOPIC = 'chatter'


class Talker(Node):
    def __init__(self):
        super().__init__('talker')
        self.pub = self.create_publisher(String, TOPIC, 10)
        self.dyn = self.create_publisher(String, self.get_parameter('t').value, 10)
        self.srv = self.create_client(AddTwoInts, 'add')
"""
LISTENER_CPP = """
#include "rclcpp/rclcpp.hpp"
// create_publisher<std_msgs::msg::String>("commented_out", 10);
class Listener : public rclcpp::Node {
public:
  Listener() : Node("listener") {
    sub_ = create_subscription<std_msgs::msg::String>(
        "chatter", 10, [this](std_msgs::msg::String::SharedPtr) {});
    srv_ = this->create_service<example_interfaces::srv::AddTwoInts>("/add", cb);
    back_ = create_publisher<std_msgs::msg::String>(topic_name_, 10);
    act_ = rclcpp_action::create_server<Fibonacci>(this, "fib", a, b, c);
  }
};
"""
CMAKE = """
add_executable(listener_exe src/listener.cpp)
add_library(many SHARED src/a.cpp src/b.cpp)
rclcpp_components_register_node(many PLUGIN "x::A" EXECUTABLE a_exe)
"""
SETUP = """
setup(entry_points={'console_scripts': ['talker_exe = py_pkg.talker:main']})
"""


def write(root, rel, text, binary=False):
    path = root / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    if binary:
        path.write_bytes(text)
    else:
        path.write_text(text, encoding="utf-8")


@pytest.fixture
def foreign(tmp_path):
    root = tmp_path / "their_ws"
    write(root, "src/py_pkg/package.xml", PACKAGE_XML.format("py_pkg"))
    write(root, "src/py_pkg/setup.py", SETUP)
    write(root, "src/py_pkg/py_pkg/__init__.py", "")
    write(root, "src/py_pkg/py_pkg/talker.py", TALKER_PY)
    write(root, "src/py_pkg/py_pkg/utils.py", "def helper():\n    return 1\n")
    write(root, "src/py_pkg/test/test_talker.py", "from rclpy.node import Node\nclass T(Node):\n    pass\n")
    write(root, "src/cpp_pkg/package.xml", PACKAGE_XML.format("cpp_pkg"))
    write(root, "src/cpp_pkg/CMakeLists.txt", CMAKE)
    write(root, "src/cpp_pkg/src/listener.cpp", LISTENER_CPP)
    write(root, "src/cpp_pkg/launch/all.launch.py", "Node(remappings=[('a', 'b')])\n")
    write(root, "build/junk/ignored.cpp", 'create_publisher<A>("no", 1);')
    write(root, "src/skipme/COLCON_IGNORE", "")
    write(root, "src/skipme/x.cpp", 'create_publisher<A>("no", 1);')
    return root


@pytest.fixture(autouse=True)
def copies_in_tmp(tmp_path, monkeypatch):
    monkeypatch.setattr(WorkspaceManager, "WORKSPACE_DIR", str(tmp_path / "Docs" / "BlueprintStudioProjects"))


def tree_digest(root):
    """Every file with its content and time: any write, even of equal bytes, changes it."""
    out = {}
    for folder, dirs, files in os.walk(root):
        for name in dirs:
            out[os.path.join(folder, name)] = "dir"
        for name in files:
            path = os.path.join(folder, name)
            with open(path, "rb") as f:
                out[path] = (hashlib.sha1(f.read()).hexdigest(), os.path.getmtime(path))
    return out


def by_file(result, rel):
    return next(n for n in result.nodes if n.file == rel)


class TestScan:
    def test_packages_and_nodes(self, foreign):
        result = fp.scan_project(str(foreign))
        assert result.packages == {"py_pkg": "src/py_pkg", "cpp_pkg": "src/cpp_pkg"}
        assert sorted(n.file for n in result.nodes) == ["src/cpp_pkg/src/listener.cpp", "src/py_pkg/py_pkg/talker.py"]

    def test_python_node(self, foreign):
        node = by_file(fp.scan_project(str(foreign)), "src/py_pkg/py_pkg/talker.py")
        assert (node.name, node.package, node.executable) == ("talker", "py_pkg", "talker_exe")
        found = {(e.kind, e.name, e.resolved) for e in node.endpoints}
        assert (fp.PUB, "chatter", True) in found                  # through a module constant
        assert (fp.CLIENT, "add", True) in found
        assert (fp.PUB, "self.get_parameter('t').value", False) in found

    def test_cpp_node(self, foreign):
        node = by_file(fp.scan_project(str(foreign)), "src/cpp_pkg/src/listener.cpp")
        assert (node.name, node.executable) == ("listener", "listener_exe")
        found = {(e.kind, e.name, e.resolved) for e in node.endpoints}
        assert found == {(fp.SUB, "chatter", True), (fp.SERVICE, "/add", True), (fp.PUB, "topic_name_", False),
                         (fp.ACTION_SERVER, "fib", True)}                # the commented call is not here
        assert next(e for e in node.endpoints if e.kind == fp.SUB).line == 7

    def test_wires_match_names_and_never_guess(self, foreign):
        result = fp.scan_project(str(foreign))
        pairs = {(l.out_port, l.in_port, l.kind) for l in result.links}
        assert pairs == {("chatter", "chatter", fp.PUB), ("srv add", "srv /add", fp.CLIENT)}

    def test_remaps_and_launch_are_reported(self, foreign):
        result = fp.scan_project(str(foreign))
        assert result.launch_files == ["src/cpp_pkg/launch/all.launch.py"]
        assert result.remapping_files == result.launch_files

    def test_broken_python_is_reported_not_fatal(self, foreign):
        write(foreign, "src/py_pkg/py_pkg/old.py", "print 'python 2'\n")
        result = fp.scan_project(str(foreign))
        assert result.unreadable == ["src/py_pkg/py_pkg/old.py"] and len(result.nodes) == 2

    def test_cp1251_source_is_read(self, foreign):
        write(foreign, "src/cpp_pkg/src/ru.cpp",
              '// Комментарий\nauto p = create_publisher<A>("ru_topic", 1);\n'.encode("cp1251"), binary=True)
        result = fp.scan_project(str(foreign))
        assert by_file(result, "src/cpp_pkg/src/ru.cpp").endpoints[0].name == "ru_topic"

    def test_library_with_many_nodes_gives_no_wrong_executable(self, foreign):
        write(foreign, "src/cpp_pkg/src/a.cpp", 'auto p = create_publisher<A>("a", 1);')
        write(foreign, "src/cpp_pkg/src/b.cpp", 'auto p = create_publisher<A>("b", 1);')
        result = fp.scan_project(str(foreign))
        assert by_file(result, "src/cpp_pkg/src/a.cpp").executable == ""

    def test_humble_action_client_with_node_interfaces(self):
        _, _, found = fp.scan_cpp('auto c = rclcpp_action::create_client<F>(n->a(), n->b(), n->c(), n->d(), "fib");')
        assert [(e.kind, e.name, e.resolved) for e in found] == [(fp.ACTION_CLIENT, "fib", True)]

    @pytest.mark.parametrize("code, expected", [
        ('p = std::make_unique<nav2_util::TwistPublisher>(node, "cmd_vel");', [(fp.PUB, "cmd_vel")]),
        ('s = std::make_shared<a::b::CostmapSubscriber>(\n  node, "costmap", 1);', [(fp.SUB, "costmap")]),
        ('auto s = nav2_util::TwistSubscriber(node, "cmd_vel", cb);', [(fp.SUB, "cmd_vel")]),
        ('p = make_unique<DWBPublisher>(node, plugin_name_);', []),                  # a variable may be anything
        ('auto n = std::make_shared<ImagePublisher>("camera_node");', []),           # a node name, not a topic
        ('TwistPublisher(nav2::LifecycleNode::SharedPtr node, const std::string & topic);', []),
        ('rclcpp::Publisher<M>::SharedPtr pub_;', []),
    ])
    def test_wrappers_only_with_a_node_and_a_literal(self, code, expected):
        _, _, found = fp.scan_cpp(code)
        assert [(e.kind, e.name) for e in found] == expected

    def test_action_methods_of_a_project_node_class(self):
        _, _, found = fp.scan_cpp('s_ = create_action_server<A>("plan", cb);\nc_ = node->create_action_client<A>("go");')
        assert [(e.kind, e.name, e.resolved) for e in found] == [
            (fp.ACTION_SERVER, "plan", True), (fp.ACTION_CLIENT, "go", True)]

    def test_free_function_of_a_project_namespace_takes_the_node_first(self):
        code = 'a = nav2::interfaces::create_action_server<A>(node, name_, cb);\n' \
               'b = nav2::interfaces::create_publisher<M>(node, "scan", 1);'
        _, _, found = fp.scan_cpp(code)
        assert [(e.kind, e.name, e.resolved) for e in found] == [
            (fp.ACTION_SERVER, "name_", False), (fp.PUB, "scan", True)]

    def test_cpp_constant_and_nested_template(self):
        code = 'const std::string kTopic = "scan";\nauto p = create_publisher<std::vector<a::B>>(kTopic, 1);'
        _, _, found = fp.scan_cpp(code)
        assert (found[0].name, found[0].resolved, found[0].msg_type) == ("scan", True, "std::vector<a::B>")

    def test_private_names_are_per_node(self):
        a = fp.ForeignNode("a", "a", "", "cpp", "a", ros_name="a", endpoints=[fp.Endpoint(fp.PUB, "~/x", True)])
        b = fp.ForeignNode("b", "b", "", "cpp", "b", ros_name="b", endpoints=[fp.Endpoint(fp.SUB, "~/x", True)])
        assert fp.find_links([a, b]) == []

    def test_scan_writes_nothing(self, foreign):
        before = tree_digest(foreign)
        fp.scan_project(str(foreign))
        assert tree_digest(foreign) == before


class TestLayout:
    def test_chain_goes_left_to_right(self):
        pos = graph_layout.layered(["c", "a", "b"], [("a", "b"), ("b", "c")], {})
        assert pos["a"][0] < pos["b"][0] < pos["c"][0]

    def test_cycle_is_laid_out(self):
        pos = graph_layout.layered(["a", "b", "c"], [("a", "b"), ("b", "c"), ("c", "a")], {})
        assert len(set(pos.values())) == 3

    def test_only_a_cycle_with_self_loop(self):
        pos = graph_layout.layered(["a", "b"], [("a", "a"), ("a", "b"), ("b", "a")], {})
        assert pos["a"] != pos["b"]

    def test_nodes_do_not_overlap(self):
        ids = [str(i) for i in range(30)]
        heights = {i: 150 for i in ids}
        pos = graph_layout.layered(ids, [("0", i) for i in ids[1:15]], heights)
        spots = sorted(pos.values())
        assert len(set(spots)) == 30
        for (x1, y1), (x2, y2) in zip(spots, spots[1:]):
            assert x1 != x2 or y2 - y1 >= 150

    def test_wide_nodes_do_not_overlap(self):
        ids = ["a", "b", "c", "lone1", "lone2", "lone3"]
        widths = {i: 1500 for i in ids}
        heights = {i: 300 for i in ids}
        pos = graph_layout.layered(ids, [("a", "b"), ("b", "c")], heights, widths)
        for one in ids:
            for other in ids:
                if one != other:
                    apart_x = abs(pos[one][0] - pos[other][0]) >= 1500
                    apart_y = abs(pos[one][1] - pos[other][1]) >= 300
                    assert apart_x or apart_y, (one, other)

    def test_empty(self):
        assert graph_layout.layered([], [], {}) == {}


class TestCopy:
    def test_copy_leaves_original_and_skips_junk(self, foreign):
        write(foreign, ".git/config", "x")
        before = tree_digest(foreign)
        copy = fp.make_copy(str(foreign))
        assert tree_digest(foreign) == before
        assert os.path.isfile(os.path.join(copy, "src/py_pkg/py_pkg/talker.py"))
        assert not os.path.exists(os.path.join(copy, ".git")) and not os.path.exists(os.path.join(copy, "build"))
        assert fp.copy_origin(copy) == str(foreign)

    def test_copies_are_not_listed_as_projects(self, foreign):
        fp.make_copy(str(foreign))
        assert WorkspaceManager.list_projects() == []

    def test_second_copy_gets_another_name_and_existing_is_found(self, foreign):
        first = fp.make_copy(str(foreign))
        assert fp.find_copy(str(foreign)) == first
        assert fp.make_copy(str(foreign)) != first

    def test_copy_of_another_project_is_not_found(self, foreign, tmp_path):
        fp.make_copy(str(foreign))
        assert fp.find_copy(str(tmp_path / "other")) is None

    def test_git_is_found_in_parents(self, tmp_path):
        (tmp_path / "repo" / ".git").mkdir(parents=True)
        (tmp_path / "repo" / "a" / "b").mkdir(parents=True)
        assert fp.has_git(str(tmp_path / "repo" / "a" / "b"))


class TestWriteSource:
    def test_keeps_encoding_and_line_endings(self, tmp_path):
        path = tmp_path / "a.cpp"
        path.write_bytes("// Текст\r\nint x;\r\n".encode("cp1251"))
        text, enc, crlf = fp.read_source(str(path))
        assert (enc, crlf) == ("cp1251", True) and "\r" not in text
        fp.write_source(str(tmp_path), "a.cpp", text + "int y;\n", enc, crlf)
        assert path.read_bytes() == "// Текст\r\nint x;\r\nint y;\r\n".encode("cp1251")

    def test_refuses_a_path_outside_root(self, tmp_path):
        (tmp_path / "root").mkdir()
        with pytest.raises(ValueError):
            fp.write_source(str(tmp_path / "root"), "../evil.cpp", "x")
        assert not (tmp_path / "evil.cpp").exists()

    def test_encoding_error_leaves_the_file(self, tmp_path):
        path = tmp_path / "a.cpp"
        path.write_bytes("// Текст\n".encode("cp1251"))
        with pytest.raises(UnicodeEncodeError):
            fp.write_source(str(tmp_path), "a.cpp", "// ✓\n", "cp1251", False)
        assert path.read_bytes() == "// Текст\n".encode("cp1251")

    def test_briefly_held_file_is_still_saved(self, tmp_path, monkeypatch):
        path = tmp_path / "a.cpp"
        path.write_text("old", encoding="utf-8")
        real, failures = os.replace, [PermissionError(), PermissionError()]

        def held_twice(source, target):
            if failures:
                raise failures.pop()
            real(source, target)

        monkeypatch.setattr(fp.os, "replace", held_twice)
        fp.write_source(str(tmp_path), "a.cpp", "new")
        assert path.read_text(encoding="utf-8") == "new"

    def test_file_held_for_good_keeps_original_and_leaves_no_temp(self, tmp_path, monkeypatch):
        path = tmp_path / "a.cpp"
        path.write_text("old", encoding="utf-8")

        def always_held(source, target):
            raise PermissionError()

        monkeypatch.setattr(fp.os, "replace", always_held)
        monkeypatch.setattr(fp.time, "sleep", lambda _: None)
        with pytest.raises(PermissionError):
            fp.write_source(str(tmp_path), "a.cpp", "new")
        assert path.read_text(encoding="utf-8") == "old"
        assert not (tmp_path / "a.cpp.studio_tmp").exists()


# ---------- the window ----------

QtWidgets = pytest.importorskip("PySide6.QtWidgets")
from PySide6 import QtCore, QtGui  # noqa: E402


@pytest.fixture(scope="module")
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def wait(cond, ms=5000):
    deadline = time.time() + ms / 1000
    while not cond() and time.time() < deadline:
        QtWidgets.QApplication.processEvents()
        time.sleep(0.005)
    return cond()


@pytest.fixture
def window(app, foreign):
    from ui.foreign_map_window import ForeignMapWindow
    made = []

    def make(path=None):
        w = ForeignMapWindow(str(path or foreign))
        made.append(w)
        assert wait(lambda: w.map is not None and w.btn_rescan.isEnabled())
        return w
    yield make
    for w in made:
        w._dirty = False
        w.close()


def node_of(w, rel):
    return w._nodes[rel]


TALKER = "src/py_pkg/py_pkg/talker.py"
LISTENER = "src/cpp_pkg/src/listener.cpp"


def rescanned(w):
    return wait(lambda: w.btn_rescan.isEnabled() and w.lbl_summary.text() != "")


def type_key(widget, key=QtCore.Qt.Key_A, text="a"):
    QtWidgets.QApplication.sendEvent(widget, QtGui.QKeyEvent(QtCore.QEvent.KeyPress, key, QtCore.Qt.NoModifier, text))


class TestHideTests:
    CHECKER = "src/foo_tests/foo_tests/checker.py"

    @pytest.mark.parametrize("package, file, expected", [
        ("nav2_system_tests", "nav2_system_tests/src/tester_node.py", True),
        ("pkg", "pkg/src/foo_test.cpp", True),
        ("pkg", "pkg/pkg/test_bar.py", True),
        ("pkg", "pkg/testing/node.cpp", True),
        ("contest_pkg", "contest_pkg/src/latest.cpp", False),
        ("pkg", "pkg/src/attestation.cpp", False),
        ("", "src/talker.cpp", False),
    ])
    def test_guess_from_names(self, package, file, expected):
        assert fp.is_test_node(fp.ForeignNode("id", "n", package, "cpp", file, "", "", [])) is expected

    def test_without_tests_drops_their_wires_and_keeps_the_rest(self):
        keep = fp.ForeignNode("a.cpp", "a", "p", "cpp", "a.cpp", "", "", [])
        other = fp.ForeignNode("b.cpp", "b", "p", "cpp", "b.cpp", "", "", [])
        gone = fp.ForeignNode("a_test.cpp", "t", "p", "cpp", "a_test.cpp", "", "", [])
        full = fp.ForeignMap(root="r", nodes=[keep, other, gone], links=[
            fp.Link("a.cpp", "x", "b.cpp", "y", "x"), fp.Link("a.cpp", "x", "a_test.cpp", "y", "x")])
        shown = fp.without_tests(full)
        assert [n.id for n in shown.nodes] == ["a.cpp", "b.cpp"]
        assert [l.in_node for l in shown.links] == ["b.cpp"]
        assert len(full.nodes) == 3 and len(full.links) == 2

    def _with_test_package(self, foreign):
        write(foreign, "src/foo_tests/package.xml", PACKAGE_XML.format("foo_tests"))
        write(foreign, self.CHECKER, TALKER_PY)

    def test_checkbox_hides_and_returns(self, window, foreign):
        self._with_test_package(foreign)
        w = window()
        everything = len(w._nodes)
        assert self.CHECKER in w._nodes
        w.chk_hide_tests.setChecked(True)
        assert self.CHECKER not in w._nodes and len(w._nodes) == everything - 1
        assert t("fmap.tests_hidden", count=1) in w.lbl_summary.text()
        w.chk_hide_tests.setChecked(False)
        assert self.CHECKER in w._nodes and len(w._nodes) == everything
        assert t("fmap.tests_hidden", count=1) not in w.lbl_summary.text()

    def test_stays_hidden_after_rescan(self, window, foreign):
        self._with_test_package(foreign)
        w = window()
        w.chk_hide_tests.setChecked(True)
        w.rescan()
        assert rescanned(w)
        assert self.CHECKER not in w._nodes and TALKER in w._nodes

    def test_open_file_of_a_hidden_node_stays_open(self, window, foreign):
        self._with_test_package(foreign)
        w = window()
        w.open_node(node_of(w, self.CHECKER))
        w.chk_hide_tests.setChecked(True)
        assert w._current == self.CHECKER and w.editor.toPlainText() != ""


PLUGIN_CPP = """
#include "pluginlib/class_list_macros.hpp"
void Layer::onInitialize() { sub_ = node->create_subscription<Scan>("scan", 1, cb); }
PLUGINLIB_EXPORT_CLASS(pkg::Layer, costmap::Layer)
"""
LAUNCHER_CPP = """
#include "pkg/amcl_node.hpp"
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pkg::AmclNode>()->get_node_base_interface());
}
"""


class TestRoles:
    def _role(self, text):
        _, ros_name, endpoints = fp.scan_cpp(text)
        return fp.cpp_role(text, ros_name, endpoints)

    def test_plugin_macros(self):
        assert self._role(PLUGIN_CPP) == fp.ROLE_PLUGIN
        assert self._role('BT_REGISTER_NODES(factory) { factory.registerNodeType<A>("A"); }') == fp.ROLE_PLUGIN

    def test_commented_out_macro_is_not_a_plugin(self):
        assert self._role('// PLUGINLIB_EXPORT_CLASS(a::B, c::D)\nauto p = create_publisher<M>("x", 1);') != fp.ROLE_PLUGIN

    def test_ports_without_a_node_class_are_helper_code(self):
        assert self._role('void C::f() { p_ = node->create_publisher<M>("x", 1); }') == fp.ROLE_HELPER

    def test_behavior_tree_node_base_is_not_a_process(self):
        code = 'class C : public BtActionNode<A> {};\nvoid C::f() { p_ = node->create_publisher<M>("x", 1); }'
        assert self._role(code) == fp.ROLE_HELPER

    def test_no_ports_no_class_no_main_is_nothing(self):
        assert self._role("rclcpp::Node * helper(); void f() {}") is None

    def test_launcher(self):
        assert self._role(LAUNCHER_CPP) == fp.ROLE_LAUNCHER

    @pytest.mark.parametrize("code", [
        'int main() { rclcpp::init(0, 0); auto p = n->create_publisher<M>("x", 1); }',          # has a port
        'int main() { rclcpp::init(0, 0); auto n = rclcpp::Node::make_shared("params"); }',      # has a name
        'class Idle : public rclcpp::Node {};\nint main() { rclcpp::init(0, 0); }',              # has a class
        'class Idle : public nav2::LifecycleNode {};\nint main() { rclcpp::init(0, 0); }',
    ])
    def test_main_with_a_node_of_its_own_stays_a_node(self, code):
        assert self._role(code) == fp.ROLE_NODE

    def test_component_is_a_node(self):
        assert self._role('RCLCPP_COMPONENTS_REGISTER_NODE(a::B)\nauto p = create_publisher<M>("x", 1);') == fp.ROLE_NODE

    def test_scan_marks_plugin_and_skips_launcher(self, foreign):
        write(foreign, "src/cpp_pkg/src/layer.cpp", PLUGIN_CPP)
        write(foreign, "src/cpp_pkg/src/main.cpp", LAUNCHER_CPP)
        result = fp.scan_project(str(foreign))
        by_id = {n.id: n for n in result.nodes}
        assert by_id["src/cpp_pkg/src/layer.cpp"].role == fp.ROLE_PLUGIN
        assert by_id[LISTENER].role == fp.ROLE_NODE
        assert "src/cpp_pkg/src/main.cpp" not in by_id
        assert result.launchers == ["src/cpp_pkg/src/main.cpp"]

    def test_ports_in_the_header_and_macro_in_a_portless_source(self, foreign):
        write(foreign, "src/cpp_pkg/src/layer.cpp", "PLUGINLIB_EXPORT_CLASS(a::Layer, b::Base)\n")
        write(foreign, "src/cpp_pkg/include/layer.hpp", 'void f() { s_ = n->create_subscription<S>("scan", 1, cb); }\n')
        by_id = {n.id: n for n in fp.scan_project(str(foreign)).nodes}
        assert by_id["src/cpp_pkg/include/layer.hpp"].role == fp.ROLE_PLUGIN

    def test_class_in_header_keeps_a_source_without_ports(self, foreign):
        # velocity_smoother in Nav2: no create_* in the .cpp, and rclcpp::Node is not spelled there
        write(foreign, "src/cpp_pkg/include/smoother.hpp", "class Smoother : public nav2::LifecycleNode {};\n")
        write(foreign, "src/cpp_pkg/src/smoother.cpp", 'Smoother::Smoother() : LifecycleNode("smoother") {}\n')
        by_id = {n.id: n for n in fp.scan_project(str(foreign)).nodes}
        node = by_id["src/cpp_pkg/src/smoother.cpp"]
        assert (node.role, node.name) == (fp.ROLE_NODE, "smoother")

    def test_main_next_to_its_class_header_is_a_node_not_a_launcher(self, foreign):
        write(foreign, "src/cpp_pkg/src/pub.hpp", "class Pub : public rclcpp::Node {};\n")
        write(foreign, "src/cpp_pkg/src/pub.cpp", 'int main() { rclcpp::init(0, 0); rclcpp::spin(make_shared<Pub>()); }\n')
        result = fp.scan_project(str(foreign))
        assert "src/cpp_pkg/src/pub.cpp" in {n.id for n in result.nodes}
        assert "src/cpp_pkg/src/pub.cpp" not in result.launchers

    def test_base_class_of_other_nodes_is_helper_code(self, foreign):
        write(foreign, "src/cpp_pkg/include/my_node.hpp",
              'class MyNode : public rclcpp::Node { void f() { p_ = create_publisher<M>(name, 1); } };\n')
        write(foreign, "src/cpp_pkg/include/real.hpp", 'class Real : public MyNode {};\n')
        by_id = {n.id: n for n in fp.scan_project(str(foreign)).nodes}
        assert by_id["src/cpp_pkg/include/my_node.hpp"].role == fp.ROLE_HELPER

    def test_python_without_a_node_class_is_helper_code(self, foreign):
        write(foreign, "src/py_pkg/py_pkg/wrap.py", "def wrap(node):\n    return node.create_publisher(M, 'x', 1)\n")
        by_id = {n.id: n for n in fp.scan_project(str(foreign)).nodes}
        assert by_id["src/py_pkg/py_pkg/wrap.py"].role == fp.ROLE_HELPER
        assert by_id[TALKER].role == fp.ROLE_NODE

    def test_plugin_keeps_its_wires_until_hidden(self, foreign):
        write(foreign, "src/cpp_pkg/src/layer.cpp", PLUGIN_CPP)
        write(foreign, "src/cpp_pkg/src/scanner.cpp", 'auto p = n->create_publisher<S>("scan", 1);')
        result = fp.scan_project(str(foreign))
        layer = "src/cpp_pkg/src/layer.cpp"
        assert any(l.in_node == layer for l in result.links)
        shown = fp.only_processes(result)
        assert layer not in [n.id for n in shown.nodes]
        assert not any(layer in (l.in_node, l.out_node) for l in shown.links)
        assert any(n.id == layer for n in result.nodes)

    def test_checkbox_and_summary(self, window, foreign):
        write(foreign, "src/cpp_pkg/src/layer.cpp", PLUGIN_CPP)
        write(foreign, "src/cpp_pkg/src/main.cpp", LAUNCHER_CPP)
        w = window()
        layer = "src/cpp_pkg/src/layer.cpp"
        assert layer in w._nodes and "src/cpp_pkg/src/main.cpp" not in w._nodes
        assert t("fmap.launchers_skipped", count=1) in w.lbl_summary.text()
        w.chk_only_processes.setChecked(True)
        assert layer not in w._nodes and TALKER in w._nodes
        assert t("fmap.non_processes_hidden", count=1) in w.lbl_summary.text()
        w.chk_only_processes.setChecked(False)
        assert layer in w._nodes


LONELY = "src/py_pkg/py_pkg/lonely.py"
LONELY_PY = """
from rclpy.node import Node


class Lonely(Node):
    def __init__(self):
        super().__init__('lonely')
        self.pub = self.create_publisher(String, 'nobody_reads', 10)
"""


class TestOnlyLinked:
    @staticmethod
    def _node(name):
        return fp.ForeignNode(name, name, "p", "cpp", name, "", "", [])

    def test_keeps_linked_drops_lonely_and_self_wired(self):
        full = fp.ForeignMap(root="r", nodes=[self._node(n) for n in ("a", "b", "lone", "loop")], links=[
            fp.Link("a", "x", "b", "y", "x"), fp.Link("loop", "x", "loop", "y", "x")])
        shown = fp.only_linked(full)
        assert [n.id for n in shown.nodes] == ["a", "b"]
        assert [(l.out_node, l.in_node) for l in shown.links] == [("a", "b")]
        assert len(full.nodes) == 4 and len(full.links) == 2

    def test_node_wired_only_to_a_test_counts_as_lonely(self):
        full = fp.ForeignMap(root="r", nodes=[self._node("a"), self._node("b_test.cpp")],
                             links=[fp.Link("a", "x", "b_test.cpp", "y", "x")])
        assert fp.only_linked(fp.without_tests(full)).nodes == []

    def test_checkbox_hides_returns_and_reports(self, window, foreign):
        write(foreign, LONELY, LONELY_PY)
        w = window()
        everything = len(w._nodes)
        assert LONELY in w._nodes
        w.chk_only_linked.setChecked(True)
        hidden = everything - len(w._nodes)
        assert LONELY not in w._nodes and hidden >= 1
        assert TALKER in w._nodes and LISTENER in w._nodes
        assert t("fmap.lonely_hidden", count=hidden) in w.lbl_summary.text()
        w.chk_only_linked.setChecked(False)
        assert len(w._nodes) == everything
        assert t("fmap.lonely_hidden", count=hidden) not in w.lbl_summary.text()

    def test_stays_on_after_rescan(self, window, foreign):
        write(foreign, LONELY, LONELY_PY)
        w = window()
        w.chk_only_linked.setChecked(True)
        w.rescan()
        assert rescanned(w)
        assert LONELY not in w._nodes and TALKER in w._nodes


class TestMapWindow:
    def test_nodes_wires_and_layout(self, window):
        w = window()
        assert set(w._nodes) == {TALKER, LISTENER}
        chatter = node_of(w, TALKER).get_output("chatter")
        assert [p.node() for p in chatter.connected_ports()] == [node_of(w, LISTENER)]
        assert node_of(w, TALKER).x_pos() < node_of(w, LISTENER).x_pos()
        assert "[py_pkg]" in node_of(w, TALKER).name()

    def test_unresolved_endpoint_is_a_port_without_a_wire(self, window):
        w = window()
        port = node_of(w, LISTENER).get_output("? topic_name_")
        assert port is not None and port.connected_ports() == []
        assert "1" in w.lbl_summary.text() or "2" in w.lbl_summary.text()

    def test_wires_are_locked(self, window):
        w = window()
        assert node_of(w, TALKER).get_output("chatter").locked()

    def test_summary_mentions_ignored_remaps(self, window):
        assert "remap" in window().lbl_summary.text()

    def test_moved_node_stays_after_rescan(self, window, foreign):
        w = window()
        node_of(w, TALKER).set_pos(1234, 567)
        write(foreign, "src/cpp_pkg/src/added.cpp", 'auto p = create_publisher<A>("chatter", 1);')
        w.rescan()
        assert wait(lambda: "src/cpp_pkg/src/added.cpp" in w._nodes)     # the map really was rebuilt
        assert node_of(w, TALKER).pos() == [1234, 567]
        assert node_of(w, LISTENER).get_input("chatter").locked()

    def test_arrange_button_puts_nodes_back(self, window):
        w = window()
        node_of(w, TALKER).set_pos(1234, 567)
        w.arrange()
        assert node_of(w, TALKER).pos() != [1234, 567]

    def test_empty_folder(self, window, tmp_path):
        (tmp_path / "empty").mkdir()
        w = window(tmp_path / "empty")
        assert not w._nodes and "No ROS 2 nodes" in w.lbl_summary.text()

    def test_cyclic_project_opens(self, window, tmp_path):
        root = tmp_path / "cycle"
        write(root, "a.cpp", 'auto x = create_publisher<A>("ab", 1); auto y = create_subscription<A>("ba", 1, c);')
        write(root, "b.cpp", 'auto x = create_publisher<A>("ba", 1); auto y = create_subscription<A>("ab", 1, c);')
        w = window(root)
        assert len(w.map.links) == 2 and node_of(w, "a.cpp").pos() != node_of(w, "b.cpp").pos()


class TestOriginalIsProtected:
    def test_opening_and_reading_write_nothing(self, window, foreign):
        before = tree_digest(foreign)
        w = window()
        w.open_node(node_of(w, TALKER))
        assert w.editor.isReadOnly() and "create_publisher" in w.editor.toPlainText()
        assert not w.save_file()
        assert tree_digest(foreign) == before

    def test_typing_asks_and_cancel_changes_nothing(self, window, foreign, monkeypatch):
        w = window()
        w.open_node(node_of(w, TALKER))
        asked = []
        monkeypatch.setattr(w, "_ask_edit_mode", lambda: asked.append(1))
        before = w.editor.toPlainText()
        type_key(w.editor)
        assert asked == [1] and w.mode == "read_only" and w.editor.toPlainText() == before

    def test_copy_is_edited_and_original_stays(self, window, foreign, monkeypatch):
        before = tree_digest(foreign)
        w = window()
        w.open_node(node_of(w, TALKER))
        monkeypatch.setattr(w, "_ask_edit_mode", lambda: "copy")
        w.request_edit()
        assert wait(lambda: w.mode == "copy" and w.btn_rescan.isEnabled())
        assert w.root != str(foreign) and fp.copy_origin(w.root) == str(foreign)
        assert wait(lambda: w._current == TALKER and "create_publisher" in w.editor.toPlainText())
        assert not w.editor.isReadOnly()

        w.editor.setPlainText(w.editor.toPlainText() + "\nself.create_publisher(String, 'new_topic', 1)\n")
        assert w.save_file()
        assert wait(lambda: node_of(w, TALKER).get_output("new_topic") is not None)
        assert "new_topic" in open(os.path.join(w.root, TALKER), encoding="utf-8").read()
        assert tree_digest(foreign) == before

    def test_existing_copy_is_reused_with_its_edits(self, window, foreign, monkeypatch):
        copy = fp.make_copy(str(foreign))
        write(type(foreign)(copy), TALKER, "# my edit\n" + TALKER_PY)
        w = window()
        monkeypatch.setattr(w, "_ask_edit_mode", lambda: "copy")
        w.request_edit()
        assert wait(lambda: w.mode == "copy" and w.btn_rescan.isEnabled())
        assert w.root == copy and "# my edit" in open(os.path.join(copy, TALKER), encoding="utf-8").read()

    def test_opening_a_copy_is_editable_at_once(self, window, foreign):
        w = window(fp.make_copy(str(foreign)))
        assert w.mode == "copy" and w.origin == str(foreign)

    def test_original_with_git_asks_no_second_question(self, window, foreign, monkeypatch):
        (foreign / ".git").mkdir()
        w = window()
        monkeypatch.setattr(w, "_ask_edit_mode", lambda: "original")
        monkeypatch.setattr(w, "_ask_really_original", lambda: pytest.fail("git is there"))
        w.request_edit()
        assert w.mode == "original" and w.root == str(foreign)

    def test_original_without_git_needs_a_yes(self, window, foreign, monkeypatch):
        before = tree_digest(foreign)
        w = window()
        monkeypatch.setattr(fp, "has_git", lambda p: False)
        monkeypatch.setattr(w, "_ask_edit_mode", lambda: "original")
        monkeypatch.setattr(w, "_ask_really_original", lambda: False)
        w.request_edit()
        assert w.mode == "read_only" and w.editor.isReadOnly()
        assert tree_digest(foreign) == before

    def test_original_without_git_after_a_yes_is_written(self, window, foreign, monkeypatch):
        w = window()
        monkeypatch.setattr(fp, "has_git", lambda p: False)
        monkeypatch.setattr(w, "_ask_edit_mode", lambda: "original")
        monkeypatch.setattr(w, "_ask_really_original", lambda: True)
        w.request_edit()
        assert w.mode == "original"
        w.open_node(node_of(w, TALKER))
        w.editor.setPlainText("# changed\n")
        assert w.save_file()
        assert (foreign / TALKER).read_text(encoding="utf-8") == "# changed\n"

    def test_opening_files_is_not_an_edit(self, window, monkeypatch):
        # the highlighter runs a moment after the file is shown and makes Qt report a text change
        w = window()
        monkeypatch.setattr(w, "_confirm_discard", lambda: pytest.fail("nobody typed") if w._dirty else True)
        nodes = list(w._nodes.values())
        assert len(nodes) >= 2
        for node in nodes + nodes:
            w.open_node(node)
            for _ in range(5):
                QtWidgets.QApplication.processEvents()
            assert not w._dirty

    def test_typing_is_an_edit_and_undoing_it_is_not(self, window, foreign, monkeypatch):
        (foreign / ".git").mkdir()
        w = window()
        monkeypatch.setattr(w, "_ask_edit_mode", lambda: "original")
        w.request_edit()
        w.open_node(node_of(w, TALKER))
        w.editor.insertPlainText("# typed\n")
        assert w._dirty
        w.editor.undo()
        assert not w._dirty

    @staticmethod
    def _mouse(widget, kind, x, held=True):
        from PySide6 import QtCore, QtGui
        point = QtCore.QPointF(x, widget.height() / 2)
        left = QtCore.Qt.LeftButton
        button = QtCore.Qt.NoButton if kind == QtCore.QEvent.MouseMove else left
        event = QtGui.QMouseEvent(kind, point, widget.mapToGlobal(point), button,
                                  left if held else QtCore.Qt.NoButton, QtCore.Qt.NoModifier)
        QtWidgets.QApplication.sendEvent(widget, event)

    def _slide_dialog(self):
        from ui.foreign_map_window import SlideConfirmDialog
        dialog = SlideConfirmDialog("t", "text", "hint")
        dialog.show()
        QtWidgets.QApplication.processEvents()
        return dialog

    def _drag(self, slider, end_x):
        from PySide6 import QtCore
        self._mouse(slider, QtCore.QEvent.MouseButtonPress, 10)
        for x in range(10, end_x, 40):
            self._mouse(slider, QtCore.QEvent.MouseMove, x)
        self._mouse(slider, QtCore.QEvent.MouseMove, end_x)
        self._mouse(slider, QtCore.QEvent.MouseButtonRelease, end_x, held=False)

    def test_slider_dragged_to_the_end_confirms(self, app):
        dialog = self._slide_dialog()
        self._drag(dialog.slider, dialog.slider.width())
        assert dialog.result() == QtWidgets.QDialog.Accepted
        dialog.deleteLater()

    def test_slider_released_halfway_returns_and_does_not_confirm(self, app):
        dialog = self._slide_dialog()
        self._drag(dialog.slider, dialog.slider.width() // 2)
        assert dialog.isVisible() and dialog.result() != QtWidgets.QDialog.Accepted
        assert dialog.slider.value() == 0
        dialog.reject()
        dialog.deleteLater()

    def test_click_at_the_far_end_does_not_confirm(self, app):
        from PySide6 import QtCore
        dialog = self._slide_dialog()
        far = dialog.slider.width() - 2
        self._mouse(dialog.slider, QtCore.QEvent.MouseButtonPress, far)
        self._mouse(dialog.slider, QtCore.QEvent.MouseButtonRelease, far, held=False)
        assert dialog.isVisible() and dialog.slider.value() == 0
        dialog.reject()
        dialog.deleteLater()

    def test_enter_does_not_confirm(self, app):
        from PySide6 import QtCore, QtTest
        dialog = self._slide_dialog()
        QtTest.QTest.keyClick(dialog, QtCore.Qt.Key_Return)
        assert dialog.result() != QtWidgets.QDialog.Accepted
        dialog.reject()
        dialog.deleteLater()

    def test_file_changed_on_disk_is_not_overwritten_silently(self, window, foreign, monkeypatch):
        copy = fp.make_copy(str(foreign))
        w = window(copy)
        w.open_node(node_of(w, TALKER))
        w.editor.setPlainText("# mine\n")
        write(type(foreign)(copy), TALKER, "# someone else\n")
        monkeypatch.setattr(w, "_ask_overwrite_changed", lambda: False)
        assert not w.save_file()
        assert "someone else" in open(os.path.join(copy, TALKER), encoding="utf-8").read()


class TestMainWindow:
    def test_button_opens_a_map_and_main_project_is_not_involved(self, app, foreign, monkeypatch):
        from ui import main_window as mw
        w = mw.RosVisualRunner()
        try:
            monkeypatch.setattr(QtWidgets.QFileDialog, "getExistingDirectory", lambda *a, **k: str(foreign))
            before = tree_digest(foreign)
            w.ui.actions["import_pkg"].click()
            window = w._map_windows[-1]
            assert wait(lambda: window.map is not None)
            assert w.current_project_path is None and not w.graph_cpp.all_nodes() and not w.graph_py.all_nodes()
            assert tree_digest(foreign) == before
        finally:
            w.close()
            w.deleteLater()
        assert not window.isVisible()

    def test_unsaved_map_keeps_the_main_window_open(self, app, foreign, monkeypatch):
        from ui import main_window as mw
        w = mw.RosVisualRunner()
        window = w.open_foreign_map(fp.make_copy(str(foreign)))
        assert wait(lambda: window.map is not None)
        window.open_node(window._nodes[TALKER])
        window.editor.setPlainText("# unsaved\n")
        monkeypatch.setattr(QtWidgets.QMessageBox, "question", lambda *a, **k: QtWidgets.QMessageBox.Cancel)
        assert w.close() is False
        window._dirty = False
        assert w.close() is True
        w.deleteLater()
