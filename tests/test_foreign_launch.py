"""Launch files are read, never run: remaps, namespaces and which nodes a file starts."""
import os

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from core import foreign_launch as fl  # noqa: E402
from core import foreign_project as fp  # noqa: E402

PY_LAUNCH = """
from launch_ros.actions import Node, PushROSNamespace
remappings = [('/tf', 'tf')]
namespace = LaunchConfiguration('namespace')
declare = DeclareLaunchArgument('namespace', default_value='robot')
def generate_launch_description():
    return LaunchDescription([
        GroupAction([
            PushROSNamespace(namespace=namespace),
            SetRemap(src='a', dst='b'),
            Node(package='p', executable='e', name='n', remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
        ]),
        Node(package='q', executable='f', namespace='/abs'),
        ComposableNode(package='p', plugin='x::Cls', name='c'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_dir, 'other_launch.py'))),
    ])
"""


class TestParsePython:
    def test_entries_scopes_and_include(self):
        got = fl.parse("a_launch.py", PY_LAUNCH)
        first, second, third = got.entries
        assert (first.package, first.executable, first.name, first.namespace) == ("p", "e", "n", "/robot")
        assert first.remaps == [("a", "b"), ("/tf", "tf"), ("cmd_vel", "cmd_vel_nav")] and first.known
        assert second.namespace == "/abs"
        assert (third.plugin, third.name) == ("x::Cls", "c")
        assert [i.file for i in got.includes] == ["other_launch.py"]

    def test_computed_remap_is_unknown_not_guessed(self):
        got = fl.parse("a.py", "Node(package='p', executable='e', remappings=make_remaps())\n")
        assert got.entries[0].remaps == [] and not got.entries[0].known

    def test_partly_computed_remaps_keep_the_known_part(self):
        code = "Node(package='p', executable='e', remappings=[('a', 'b'), ('c', name())])\n"
        entry = fl.parse("a.py", code).entries[0]
        assert entry.remaps == [("a", "b")] and not entry.known

    def test_name_assigned_twice_is_unknown(self):
        code = "r = [('a', 'b')]\nr = [('c', 'd')]\nNode(package='p', executable='e', remappings=r)\n"
        entry = fl.parse("a.py", code).entries[0]
        assert entry.remaps == [] and not entry.known

    def test_computed_namespace_is_unknown(self):
        entry = fl.parse("a.py", "Node(package='p', executable='e', namespace=compute())\n").entries[0]
        assert entry.namespace == "" and not entry.known

    def test_nothing_is_executed(self, tmp_path):
        marker = tmp_path / "ran"
        code = f"open({str(marker)!r}, 'w').close()\nNode(package='p', executable='e')\n"
        assert len(fl.parse("a.py", code).entries) == 1
        assert not marker.exists()

    @pytest.mark.parametrize("rel, text", [
        ("a.py", "def ("), ("a.xml", "<launch><node"), ("a.yaml", "a: [b"), ("a.txt", "whatever"),
    ])
    def test_broken_file_describes_nothing(self, rel, text):
        got = fl.parse(rel, text)
        assert got.entries == [] and got.includes == []


class TestParseXmlYaml:
    def test_xml(self):
        code = """<launch>
          <arg name="ns" default="robot"/>
          <group>
            <push-ros-namespace namespace="$(var ns)"/>
            <node pkg="p" exec="e" name="n"><remap from="a" to="b"/></node>
          </group>
          <node pkg="q" exec="f" namespace="$(env X)"/>
          <include file="$(find-pkg-share p)/launch/other.launch.xml"/>
        </launch>"""
        got = fl.parse("a.launch.xml", code)
        first, second = got.entries
        assert (first.namespace, first.remaps, first.known) == ("/robot", [("a", "b")], True)
        assert second.namespace == "" and not second.known
        assert [i.file for i in got.includes] == ["other.launch.xml"]

    def test_xml_that_is_not_a_launch_file(self):
        assert fl.parse("config.xml", '<robot><node pkg="p" exec="e"/></robot>').entries == []

    def test_yaml(self):
        code = """
launch:
  - node:
      pkg: p
      exec: e
      name: n
      namespace: ns
      remap:
        - {from: a, to: b}
  - include: {file: "$(find-pkg-share p)/launch/other.launch.yaml"}
"""
        got = fl.parse("a.launch.yaml", code)
        entry = got.entries[0]
        assert (entry.package, entry.name, entry.namespace, entry.remaps) == ("p", "n", "/ns", [("a", "b")])
        assert [i.file for i in got.includes] == ["other.launch.yaml"]


PACKAGE_XML = "<package format='3'><name>{}</name></package>"
PUB_CPP = """
class Pub : public rclcpp::Node {
  Pub() : Node("pub") { p_ = create_publisher<M>("cmd_vel", 1); q_ = create_publisher<M>("~/state", 1); }
};
"""
SUB_CPP = """
class Sub : public rclcpp::Node {
  Sub() : Node("sub") { s_ = create_subscription<M>("cmd_vel_nav", 1, cb); r_ = create_subscription<M>("cmd_vel", 1, cb); }
};
"""
NODE_HPP = "class Server : public nav2::LifecycleNode {};\n"
NODE_CPP = 'Server::Server() : LifecycleNode("server") { a_ = create_publisher<M>("out", 1); }\n'
MAIN_CPP = 'int main() { rclcpp::init(0, 0); rclcpp::spin(std::make_shared<ns::Server>()); }\n'
CMAKE = """
set(executable_name server_exe)
add_executable(${executable_name} src/main.cpp)
add_executable(pub_exe src/pub.cpp)
add_executable(sub_exe src/sub.cpp)
"""


def write(root, rel, text):
    path = root / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


@pytest.fixture
def project(tmp_path):
    root = tmp_path / "ws"
    write(root, "pkg/package.xml", PACKAGE_XML.format("pkg"))
    write(root, "pkg/CMakeLists.txt", CMAKE)
    write(root, "pkg/src/pub.cpp", PUB_CPP)
    write(root, "pkg/src/sub.cpp", SUB_CPP)
    write(root, "pkg/src/lonely_tool.cpp", "class Tool : public rclcpp::Node {};\n")
    write(root, "pkg/include/server.hpp", NODE_HPP)
    write(root, "pkg/src/server.cpp", NODE_CPP)
    write(root, "pkg/src/main.cpp", MAIN_CPP)
    return root


def launch(root, text, rel="pkg/launch/a_launch.py"):
    write(root, rel, text)
    return fp.scan_project(str(root))


def wires(result):
    return {(l.out_node.rsplit("/", 1)[-1], l.in_node.rsplit("/", 1)[-1], l.out_port, l.in_port) for l in result.links}


NODES = "Node(package='pkg', executable='pub_exe')\nNode(package='pkg', executable='sub_exe')\n"


class TestApply:
    def test_shows_only_what_is_started(self, project):
        result = launch(project, NODES)
        assert "pkg/src/lonely_tool.cpp" in {n.id for n in result.nodes}
        shown = fp.apply_launch(result, "pkg/launch/a_launch.py")
        assert {n.id for n in shown.nodes} == {"pkg/src/pub.cpp", "pkg/src/sub.cpp"}

    def test_original_map_is_not_changed(self, project):
        result = launch(project, "Node(package='pkg', executable='pub_exe', remappings=[('cmd_vel', 'x')])\n")
        fp.apply_launch(result, "pkg/launch/a_launch.py")
        node = next(n for n in result.nodes if n.id == "pkg/src/pub.cpp")
        assert "cmd_vel" in [e.name for e in node.endpoints] and node.namespace == ""

    def test_remap_moves_a_wire(self, project):
        result = launch(project, "Node(package='pkg', executable='pub_exe', remappings=[('cmd_vel', 'cmd_vel_nav')])\n"
                                 "Node(package='pkg', executable='sub_exe')\n")
        assert ("pub.cpp", "sub.cpp", "cmd_vel", "cmd_vel") in wires(result)
        shown = fp.apply_launch(result, "pkg/launch/a_launch.py")
        assert wires(shown) == {("pub.cpp", "sub.cpp", "cmd_vel_nav", "cmd_vel_nav")}
        pub = next(n for n in shown.nodes if n.id == "pkg/src/pub.cpp")
        moved = next(e for e in pub.endpoints if e.name == "cmd_vel_nav")
        assert moved.original == "cmd_vel"

    def test_different_namespaces_separate_relative_names(self, project):
        result = launch(project, "Node(package='pkg', executable='pub_exe', namespace='a')\n"
                                 "Node(package='pkg', executable='sub_exe', namespace='b')\n")
        assert wires(fp.apply_launch(result, "pkg/launch/a_launch.py")) == set()

    def test_same_namespace_keeps_the_wire(self, project):
        result = launch(project, "Node(package='pkg', executable='pub_exe', namespace='a')\n"
                                 "Node(package='pkg', executable='sub_exe', namespace='a')\n")
        assert ("pub.cpp", "sub.cpp", "cmd_vel", "cmd_vel") in wires(fp.apply_launch(result, "pkg/launch/a_launch.py"))

    def test_absolute_name_ignores_the_namespace(self, project):
        result = launch(project, "Node(package='pkg', executable='pub_exe', namespace='a', remappings=[('cmd_vel', '/shared')])\n"
                                 "Node(package='pkg', executable='sub_exe', namespace='b', remappings=[('cmd_vel', '/shared')])\n")
        assert ("pub.cpp", "sub.cpp", "/shared", "/shared") in wires(fp.apply_launch(result, "pkg/launch/a_launch.py"))

    def test_launch_name_replaces_the_name_and_private_names_follow(self, project):
        result = launch(project, "Node(package='pkg', executable='pub_exe', name='renamed', namespace='a')\n")
        node = fp.apply_launch(result, "pkg/launch/a_launch.py").nodes[0]
        assert node.name == "renamed"
        assert node.key(next(e for e in node.endpoints if e.name == "~/state")) == "/a/renamed/state"

    def test_executable_through_a_launcher_reaches_the_class(self, project):
        # Nav2: set(executable_name ...), add_executable(${executable_name} src/main.cpp), main starts a class
        result = launch(project, "Node(package='pkg', executable='server_exe', name='srv1')\n")
        assert result.launchers == ["pkg/src/main.cpp"]
        shown = fp.apply_launch(result, "pkg/launch/a_launch.py")
        assert [(n.id, n.name, n.executable) for n in shown.nodes] == [("pkg/src/server.cpp", "srv1", "server_exe")]

    def test_executable_registered_for_a_class_in_a_shared_library(self, project):
        # demo_nodes_cpp: one library with many sources, and an executable per class
        write(project, "pkg/CMakeLists.txt", CMAKE + """
add_library(many SHARED src/a.cpp src/b.cpp)
rclcpp_components_register_node(many PLUGIN "ns::Alpha" EXECUTABLE alpha_exe)
rclcpp_components_register_node(many PLUGIN "ns::Beta" EXECUTABLE beta_exe)
""")
        write(project, "pkg/src/a.cpp", 'class Alpha : public rclcpp::Node { Alpha() : Node("same") {} };\n')
        write(project, "pkg/src/b.cpp", 'class Beta : public rclcpp::Node { Beta() : Node("same") {} };\n')
        result = launch(project, "Node(package='pkg', executable='beta_exe')\n")
        shown = fp.apply_launch(result, "pkg/launch/a_launch.py")
        assert ([n.id for n in shown.nodes], shown.launch_missing) == (["pkg/src/b.cpp"], [])

    def test_ambiguous_name_is_not_guessed(self, project):
        write(project, "pkg/src/a.cpp", 'class Alpha : public rclcpp::Node { Alpha() : Node("same") {} };\n')
        write(project, "pkg/src/b.cpp", 'class Beta : public rclcpp::Node { Beta() : Node("same") {} };\n')
        result = launch(project, "Node(package='pkg', executable='same')\n")
        shown = fp.apply_launch(result, "pkg/launch/a_launch.py")
        assert (shown.nodes, shown.launch_missing) == ([], ["pkg/same"])

    def test_file_named_like_the_executable_settles_an_ambiguous_name(self, project):
        # demo_nodes_cpp builds it through its own CMake function, and two files use the same node name
        write(project, "pkg/src/my_client.cpp", 'int main() { auto n = rclcpp::Node::make_shared("same"); }\n')
        write(project, "pkg/src/other.cpp", 'int main() { auto n = rclcpp::Node::make_shared("same"); }\n')
        result = launch(project, "Node(package='pkg', executable='my_client')\n")
        assert [n.id for n in fp.apply_launch(result, "pkg/launch/a_launch.py").nodes] == ["pkg/src/my_client.cpp"]

    def test_remap_reaches_a_port_behind_a_wrapper(self, project):
        write(project, "pkg/CMakeLists.txt", CMAKE + "add_executable(ctrl_exe src/ctrl.cpp)\nadd_executable(smooth_exe src/smooth.cpp)\n")
        write(project, "pkg/src/ctrl.cpp", 'class Ctrl : public nav2::LifecycleNode { void f() {\n'
                                           '  p_ = std::make_unique<nav2_util::TwistPublisher>(node, "cmd_vel"); } };\n')
        write(project, "pkg/src/smooth.cpp", 'class Smooth : public nav2::LifecycleNode { void f() {\n'
                                             '  s_ = std::make_unique<nav2_util::TwistSubscriber>(\n    node, "cmd_vel", cb); } };\n')
        result = launch(project, "Node(package='pkg', executable='ctrl_exe', remappings=[('cmd_vel', 'cmd_vel_nav')])\n"
                                 "Node(package='pkg', executable='smooth_exe', remappings=[('cmd_vel', 'cmd_vel_nav')])\n")
        assert wires(fp.apply_launch(result, "pkg/launch/a_launch.py")) == {
            ("ctrl.cpp", "smooth.cpp", "cmd_vel_nav", "cmd_vel_nav")}

    def test_composable_node_by_class(self, project):
        result = launch(project, "ComposableNode(package='pkg', plugin='ns::Server', name='srv2')\n")
        assert [(n.id, n.name) for n in fp.apply_launch(result, "pkg/launch/a_launch.py").nodes] == [
            ("pkg/src/server.cpp", "srv2")]

    def test_not_in_this_project_is_reported(self, project):
        result = launch(project, "Node(package='rviz2', executable='rviz2')\n" + NODES)
        assert fp.apply_launch(result, "pkg/launch/a_launch.py").launch_missing == ["rviz2/rviz2"]

    def test_unknown_entries_are_counted(self, project):
        result = launch(project, "Node(package='pkg', executable='pub_exe', remappings=compute())\n")
        assert fp.apply_launch(result, "pkg/launch/a_launch.py").launch_unknown == 1

    def test_started_twice_keeps_the_first(self, project):
        result = launch(project, "Node(package='pkg', executable='server_exe', name='first')\n"
                                 "ComposableNode(package='pkg', plugin='ns::Server', name='second')\n")
        assert [n.name for n in fp.apply_launch(result, "pkg/launch/a_launch.py").nodes] == ["first"]

    def test_include_with_namespace_and_remap(self, project):
        write(project, "pkg/launch/inner_launch.py", "Node(package='pkg', executable='pub_exe')\n")
        result = launch(project, """
GroupAction([
    PushROSNamespace(namespace='ns'),
    SetRemap(src='cmd_vel', dst='x'),
    IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(d, 'inner_launch.py'))),
])
""")
        node = fp.apply_launch(result, "pkg/launch/a_launch.py").nodes[0]
        assert node.namespace == "/ns" and "x" in [e.name for e in node.endpoints]

    def test_include_cycle_and_missing_include(self, project):
        write(project, "pkg/launch/b_launch.py", """
IncludeLaunchDescription(S(os.path.join(d, 'a_launch.py')))
Node(package='pkg', executable='sub_exe')
""")
        result = launch(project, """
IncludeLaunchDescription(S(os.path.join(d, 'b_launch.py')))
IncludeLaunchDescription(S(os.path.join(d, 'gone_launch.py')))
Node(package='pkg', executable='pub_exe')
""")
        shown = fp.apply_launch(result, "pkg/launch/a_launch.py")
        assert {n.id for n in shown.nodes} == {"pkg/src/pub.cpp", "pkg/src/sub.cpp"}
        assert shown.launch_missing == ["gone_launch.py"]

    def test_include_prefers_the_same_folder(self, project):
        write(project, "pkg/launch/inner_launch.py", "Node(package='pkg', executable='pub_exe')\n")
        write(project, "other/launch/inner_launch.py", "Node(package='pkg', executable='sub_exe')\n")
        result = launch(project, "IncludeLaunchDescription(S(os.path.join(d, 'inner_launch.py')))\n")
        assert [n.id for n in fp.apply_launch(result, "pkg/launch/a_launch.py").nodes] == ["pkg/src/pub.cpp"]

    def test_file_that_describes_nothing_is_not_offered(self, project):
        result = launch(project, "x = 1\n")
        assert result.launches == {} and result.launch_files == ["pkg/launch/a_launch.py"]


QtWidgets = pytest.importorskip("PySide6.QtWidgets")


@pytest.fixture
def window(project):
    from PySide6 import QtCore
    from ui.foreign_map_window import ForeignMapWindow
    QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    made = []

    def spin_until(cond):
        timer = QtCore.QElapsedTimer()
        timer.start()
        while not cond() and timer.elapsed() < 5000:
            QtWidgets.QApplication.processEvents()
        return cond()

    def make():
        w = ForeignMapWindow(str(project))
        made.append(w)
        assert spin_until(lambda: w.map is not None and w.btn_rescan.isEnabled())
        return w
    make.spin_until = spin_until
    yield make
    for w in made:
        w._dirty = False
        w.close()


class TestWindow:
    def choose(self, w, rel):
        w.cmb_launch.setCurrentIndex(w.cmb_launch.findData(rel))

    def test_choice_filters_applies_and_returns(self, project, window):
        from core.i18n import t
        rel = "pkg/launch/a_launch.py"
        write(project, rel, "Node(package='pkg', executable='pub_exe', remappings=[('cmd_vel', 'cmd_vel_nav')])\n"
                            "Node(package='pkg', executable='sub_exe')\nNode(package='rviz2', executable='rviz2')\n")
        w = window()
        assert w.cmb_launch.count() == 2 and "pkg/src/lonely_tool.cpp" in w._nodes
        self.choose(w, rel)
        assert set(w._nodes) == {"pkg/src/pub.cpp", "pkg/src/sub.cpp"}
        pub = w._nodes["pkg/src/pub.cpp"]
        assert pub.get_output("cmd_vel_nav") is not None
        assert [p.name() for p in pub.get_output("cmd_vel_nav").connected_ports()] == ["cmd_vel_nav"]
        assert t("fmap.launch_applied", file="a_launch.py") in w.lbl_summary.text()
        assert "rviz2/rviz2" in w.lbl_summary.text()
        w.cmb_launch.setCurrentIndex(0)
        assert "pkg/src/lonely_tool.cpp" in w._nodes
        assert w._nodes["pkg/src/pub.cpp"].get_output("cmd_vel") is not None

    def test_choice_survives_a_rescan(self, project, window):
        rel = "pkg/launch/a_launch.py"
        write(project, rel, NODES)
        w = window()
        self.choose(w, rel)
        w.rescan()
        assert window.spin_until(lambda: w.btn_rescan.isEnabled())
        assert w.cmb_launch.currentData() == rel and set(w._nodes) == {"pkg/src/pub.cpp", "pkg/src/sub.cpp"}

    def test_filters_work_on_top_of_a_launch(self, project, window):
        rel = "pkg/launch/a_launch.py"
        write(project, rel, "Node(package='pkg', executable='pub_exe')\nNode(package='pkg', executable='server_exe')\n")
        w = window()
        self.choose(w, rel)
        assert set(w._nodes) == {"pkg/src/pub.cpp", "pkg/src/server.cpp"}
        w.chk_only_linked.setChecked(True)
        assert w._nodes == {}

    def test_launch_file_is_not_changed_or_run(self, project, window):
        rel = "pkg/launch/a_launch.py"
        marker = project / "ran"
        text = f"open({str(marker)!r}, 'w').close()\n" + NODES
        write(project, rel, text)
        w = window()
        self.choose(w, rel)
        assert not marker.exists()
        assert (project / rel).read_text(encoding="utf-8") == text
