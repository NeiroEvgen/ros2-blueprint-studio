"""The live graph: the container is locked down, its result is added to the map and failures are not hidden."""
import io
import os
import shutil
import subprocess

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6 import QtWidgets  # noqa: E402

from core import foreign_project as fp  # noqa: E402
from core import live_graph as lg  # noqa: E402
from core import live_probe  # noqa: E402


def live_node(name, **ports):
    return {"name": name, **{k: ports.get(k, []) for k in ("publishers", "subscribers", "services", "clients")}}


def static_node(name, *endpoints, node_id=None):
    return fp.ForeignNode(id=node_id or f"{name}.py", name=name, package="p", language="python",
                          file=f"{name}.py", ros_name=name, endpoints=list(endpoints))


STRING = ["std_msgs/msg/String"]


class TestLockedDown:
    def argv(self, tmp_path):
        return lg.LiveRun(str(tmp_path), "p/launch/a.launch.py").argv(4 * 1024 ** 3)

    def test_no_network_no_capabilities_read_only_sources(self, tmp_path):
        argv = self.argv(tmp_path)
        assert argv[argv.index("--network") + 1] == "none"
        assert argv[argv.index("--cap-drop") + 1] == "ALL"
        assert "no-new-privileges" in argv
        assert f"{tmp_path}:/src:ro" in argv

    def test_only_the_project_and_its_volume_are_mounted(self, tmp_path):
        argv = self.argv(tmp_path)
        mounts = [argv[i + 1] for i, a in enumerate(argv) if a == "-v"]
        assert mounts == [f"{tmp_path}:/src:ro", f"{lg.volume_name(str(tmp_path))}:/ws"]

    def test_limits_that_keep_a_build_from_hanging_docker(self, tmp_path):
        argv = self.argv(tmp_path)
        assert argv[argv.index("--memory") + 1] == str(4 * 1024 ** 3)
        assert argv[argv.index("--memory-swap") + 1] == str(4 * 1024 ** 3)
        assert f"MAKEFLAGS=-j{lg.COMPILE_JOBS}" in argv
        assert f"--parallel-workers {lg.PARALLEL_PACKAGES}" in lg.run_script("a.py")
        assert "timeout -k 10" in lg.run_script("a.py")

    def test_memory_limit_leaves_room_for_the_vm(self):
        assert lg.memory_limit(8 * 1024 ** 3) == 6 * 1024 ** 3
        assert lg.memory_limit(1024 ** 3) == lg.MIN_MEMORY

    def test_probe_starts_before_the_launch_file(self):
        script = lg.run_script("a.py")
        assert script.index('python3 -u -c "$0"') < script.index("ros2 launch")

    def test_launch_path_is_quoted(self):
        assert "ros2 launch '/src/my pkg/$(boom).py'" in lg.run_script("my pkg/$(boom).py")

    def test_probe_source_imports_nothing_from_studio(self):
        with open(lg.PROBE_PATH, encoding="utf-8") as f:
            assert "from core" not in f.read()


class FakeProc:
    def __init__(self, text, code=0):
        self.stdout = io.StringIO(text)
        self.code = code
        self.killed = False

    def wait(self):
        return self.code

    def poll(self):
        return None

    def kill(self):
        self.killed = True


@pytest.fixture
def fake_docker(monkeypatch):
    """Popen answers with the given text; `docker info` and `docker rm` are recorded."""
    state = {"text": "", "code": 0, "calls": [], "proc": None}

    def fake_run(argv, **kw):
        state["calls"].append(argv)
        return subprocess.CompletedProcess(argv, 0, stdout=str(8 * 1024 ** 3), stderr="")

    def fake_popen(argv, **kw):
        state["proc"] = FakeProc(state["text"], state["code"])
        return state["proc"]

    monkeypatch.setattr(lg.subprocess, "run", fake_run)
    monkeypatch.setattr(lg.subprocess, "Popen", fake_popen)
    return state


class TestRun:
    def run(self, tmp_path, fake_docker, text, code=0):
        fake_docker.update(text=text, code=code)
        lines = []
        return lg.LiveRun(str(tmp_path), "a.py").run(lines.append), lines

    def test_report_with_nodes_and_built_packages(self, tmp_path, fake_docker):
        report, lines = self.run(tmp_path, fake_docker, "Starting >>> p\nSTUDIO_BUILD_EXIT 0\nSTUDIO_BUILT p q\n"
                                 '{"nodes": [{"name": "/talker"}]}\nSTUDIO_LAUNCH_LOG\n[talker] hi\n')
        assert report.built == ["p", "q"] and not report.build_failed
        assert report.nodes == [{"name": "/talker"}]
        assert report.launch_log == ["[talker] hi"]
        assert lines == ["Starting >>> p"]

    def test_a_leftover_container_is_removed_first(self, tmp_path, fake_docker):
        self.run(tmp_path, fake_docker, "STUDIO_BUILD_EXIT 0\nSTUDIO_BUILT p\n")
        assert ["docker", "rm", "-f", lg.container_name(str(tmp_path))] in fake_docker["calls"]

    def test_a_failed_package_is_reported(self, tmp_path, fake_docker):
        report, _ = self.run(tmp_path, fake_docker, "STUDIO_BUILD_EXIT 1\nSTUDIO_BUILT p\n")
        assert report.build_failed

    def test_build_output_cannot_pretend_to_be_the_report(self, tmp_path, fake_docker):
        report, lines = self.run(tmp_path, fake_docker,
                                 '{"nodes": [{"name": "/fake"}]}\nSTUDIO_BUILD_EXIT 0\nSTUDIO_BUILT p\n')
        assert report.nodes == [] and lines == ['{"nodes": [{"name": "/fake"}]}']

    def test_broken_report_is_empty_not_a_crash(self, tmp_path, fake_docker):
        report, _ = self.run(tmp_path, fake_docker, 'STUDIO_BUILD_EXIT 0\nSTUDIO_BUILT p\n{"nodes": [oops\n')
        assert report.nodes == []

    @pytest.mark.parametrize("text,code", [("STUDIO_BUILD_EXIT 0\nSTUDIO_BUILT\n", "nothing_built"),
                                           ("STUDIO_BUILD_EXIT 124\nSTUDIO_BUILT p\n", "timeout"),
                                           ("docker: Error\n", "docker_failed")])
    def test_failures_are_not_an_empty_map(self, tmp_path, fake_docker, text, code):
        with pytest.raises(lg.LiveError) as caught:
            self.run(tmp_path, fake_docker, text, 125)
        assert caught.value.code == code

    def test_a_stopped_run_says_so(self, tmp_path, fake_docker):
        fake_docker["text"] = "STUDIO_BUILD_EXIT 0\nSTUDIO_BUILT p\n"
        run = lg.LiveRun(str(tmp_path), "a.py")
        run.stop()
        with pytest.raises(lg.LiveError) as caught:
            run.run()
        assert caught.value.code == "cancelled" and fake_docker["proc"] is None

    def test_stop_kills_the_client_of_a_hung_engine(self, tmp_path, fake_docker):
        run = lg.LiveRun(str(tmp_path), "a.py")
        run._proc = proc = FakeProc("")
        run.stop()
        assert proc.killed

    def test_no_docker(self, tmp_path, monkeypatch):
        def missing(*a, **kw):
            raise FileNotFoundError("docker")
        monkeypatch.setattr(lg.subprocess, "run", missing)
        with pytest.raises(lg.LiveError) as caught:
            lg.LiveRun(str(tmp_path), "a.py").run()
        assert caught.value.code == "no_docker"


class TestRemoveBuilds:
    def fake(self, monkeypatch, listing="", in_use=(), list_code=0):
        calls = []

        def run(argv, **kw):
            calls.append(argv)
            if argv[:3] == ["docker", "volume", "ls"]:
                return subprocess.CompletedProcess(argv, list_code, stdout=listing, stderr="engine down")
            return subprocess.CompletedProcess(argv, 1 if argv[-1] in in_use else 0, stdout="", stderr="")
        monkeypatch.setattr(lg.subprocess, "run", run)
        return calls

    def test_only_our_volumes_go(self, monkeypatch):
        calls = self.fake(monkeypatch, "studio_live_ws_a\nmy_studio_live_ws_data\nstudio_live_ws_b\n")
        assert lg.remove_builds() == 2
        assert [c[-1] for c in calls if c[:3] == ["docker", "volume", "rm"]] == ["studio_live_ws_a", "studio_live_ws_b"]

    def test_a_volume_in_use_is_not_counted(self, monkeypatch):
        self.fake(monkeypatch, "studio_live_ws_a\nstudio_live_ws_b\n", in_use=("studio_live_ws_a",))
        assert lg.remove_builds() == 1

    def test_no_docker(self, monkeypatch):
        self.fake(monkeypatch, list_code=1)
        with pytest.raises(lg.LiveError) as caught:
            lg.remove_builds()
        assert caught.value.code == "no_docker"


class TestVisibleNodes:
    def test_helper_nodes_and_noise_topics_go(self):
        got = lg.visible_nodes([live_node("/launch_ros_48", clients=[["/x/change_state", ["t"]]]),
                                live_node("/talker", publishers=[["/rosout", ["t"]], ["/parameter_events", ["t"]],
                                                                 ["/chatter", STRING]])])
        assert got == {"/talker": [(fp.PUB, "/chatter", STRING[0])]}

    def test_automatic_services_are_hidden_when_nobody_calls_them(self):
        got = lg.visible_nodes([live_node("/a", services=[["/a/get_parameters", ["t"]], ["/a/change_state", ["t"]]])])
        assert got == {"/a": []}

    def test_automatic_service_stays_when_another_node_calls_it(self):
        got = lg.visible_nodes([live_node("/lc_talker", services=[["/lc_talker/change_state", ["t"]]]),
                                live_node("/lc_client", clients=[["/lc_talker/change_state", ["t"]]])])
        assert got["/lc_talker"] == [(fp.SERVICE, "/lc_talker/change_state", "t")]
        assert got["/lc_client"] == [(fp.CLIENT, "/lc_talker/change_state", "t")]

    def test_a_helper_calling_it_does_not_count(self):
        got = lg.visible_nodes([live_node("/lc_talker", services=[["/lc_talker/change_state", ["t"]]]),
                                live_node("/launch_ros_7", clients=[["/lc_talker/change_state", ["t"]]])])
        assert got == {"/lc_talker": []}

    def test_an_action_is_one_port(self):
        got = lg.visible_nodes([live_node("/server", publishers=[["/fib/_action/feedback", ["t"]]],
                                          services=[["/fib/_action/send_goal", ["a/action/Fib_SendGoal"]],
                                                    ["/fib/_action/cancel_goal", ["t"]],
                                                    ["/fib/_action/get_result", ["t"]]]),
                                live_node("/client", clients=[["/fib/_action/send_goal", ["a/action/Fib_SendGoal"]]])])
        assert got["/server"] == [(fp.ACTION_SERVER, "/fib", "a/action/Fib")]
        assert got["/client"] == [(fp.ACTION_CLIENT, "/fib", "a/action/Fib")]


def report_of(*nodes, built=("p",)):
    return lg.LiveReport("a.py", nodes=list(nodes), built=list(built))


class TestMerge:
    def test_a_wire_the_code_did_not_show(self):
        pub = static_node("pub", fp.Endpoint(fp.PUB, "name_from_param", False))
        sub = static_node("sub", fp.Endpoint(fp.SUB, "chatter", True))
        shown = fp.ForeignMap(root="", packages={"p": "p"}, nodes=[pub, sub])
        got = lg.merge_live(shown, report_of(live_node("/pub", publishers=[["/chatter", STRING]]),
                                             live_node("/sub", subscribers=[["/chatter", STRING]])))
        assert [(l.out_node, l.in_node) for l in got.links] == [("pub.py", "sub.py")]
        assert got.live_new_links == 1 and got.live_seen == 2
        added = got.nodes[0].endpoints[-1]
        assert added.live and added.msg_type == STRING[0]

    def test_a_port_the_code_shows_is_not_doubled(self):
        node = static_node("sub", fp.Endpoint(fp.SUB, "chatter", True))
        got = lg.merge_live(fp.ForeignMap(root="", nodes=[node]),
                            report_of(live_node("/sub", subscribers=[["/chatter", STRING]])))
        assert len(got.nodes[0].endpoints) == 1 and not got.nodes[0].endpoints[0].live

    @staticmethod
    def unnamed(stem, *endpoints):
        node = static_node(stem, *endpoints)
        node.ros_name = ""
        return node

    def test_name_hidden_in_a_constructor_is_matched_by_ports(self):
        # the lifecycle demo: the file is lifecycle_listener.cpp, the node calls itself lc_listener
        node = self.unnamed("lifecycle_listener", fp.Endpoint(fp.SUB, "lifecycle_chatter", True))
        got = lg.merge_live(fp.ForeignMap(root="", nodes=[node]), report_of(
            live_node("/lc_listener", subscribers=[["/lifecycle_chatter", STRING], ["/other", STRING]])))
        assert [(n.id, n.name) for n in got.nodes] == [("lifecycle_listener.py", "lc_listener")]
        assert got.live_not_seen == []
        assert [e.name for e in got.nodes[0].endpoints] == ["lifecycle_chatter", "/other"]

    def test_two_live_candidates_are_not_guessed(self):
        node = self.unnamed("file", fp.Endpoint(fp.SUB, "chatter", True))
        got = lg.merge_live(fp.ForeignMap(root="", nodes=[node]), report_of(
            live_node("/a", subscribers=[["/chatter", STRING]]), live_node("/b", subscribers=[["/chatter", STRING]])))
        assert sorted(n.name for n in got.nodes) == ["a", "b", "file"] and got.live_not_seen == ["file"]

    def test_two_static_nodes_cannot_claim_one_live_node(self):
        one = self.unnamed("one", fp.Endpoint(fp.SUB, "chatter", True))
        two = self.unnamed("two", fp.Endpoint(fp.SUB, "chatter", True))
        got = lg.merge_live(fp.ForeignMap(root="", nodes=[one, two]),
                            report_of(live_node("/a", subscribers=[["/chatter", STRING]])))
        assert sorted(n.name for n in got.nodes) == ["a", "one", "two"]

    def test_a_port_missing_from_the_live_node_blocks_the_match(self):
        node = self.unnamed("file", fp.Endpoint(fp.SUB, "chatter", True), fp.Endpoint(fp.PUB, "out", True))
        got = lg.merge_live(fp.ForeignMap(root="", nodes=[node]),
                            report_of(live_node("/a", subscribers=[["/chatter", STRING]])))
        assert sorted(n.name for n in got.nodes) == ["a", "file"]

    def test_a_known_name_is_never_matched_by_ports(self):
        node = static_node("known", fp.Endpoint(fp.SUB, "chatter", True))
        got = lg.merge_live(fp.ForeignMap(root="", nodes=[node]),
                            report_of(live_node("/other", subscribers=[["/chatter", STRING]])))
        assert sorted(n.name for n in got.nodes) == ["known", "other"]

    def test_a_namespace_from_the_launch_file_is_matched(self):
        node = static_node("sub")
        node.namespace = "/robot"
        got = lg.merge_live(fp.ForeignMap(root="", nodes=[node]),
                            report_of(live_node("/robot/sub", subscribers=[["/robot/chatter", STRING]])))
        assert len(got.nodes) == 1 and got.nodes[0].endpoints[0].name == "/robot/chatter"

    def test_a_node_not_seen_stays_and_is_named(self):
        client = static_node("client", fp.Endpoint(fp.CLIENT, "add", True))
        server = static_node("server", fp.Endpoint(fp.SERVICE, "add", True))
        shown = fp.ForeignMap(root="", nodes=[client, server], links=fp.find_links([client, server]))
        got = lg.merge_live(shown, report_of(live_node("/server", services=[["/add", ["t"]]])))
        assert [n.name for n in got.nodes] == ["client", "server"]
        assert len(got.links) == 1 and got.live_not_seen == ["client"]

    def test_a_running_node_without_source_is_added(self):
        got = lg.merge_live(fp.ForeignMap(root=""), report_of(live_node("/ns/rsp", publishers=[["/tf", ["t"]]])))
        node = got.nodes[0]
        assert node.role == fp.ROLE_LIVE and node.id == "live:/ns/rsp"
        assert (node.name, node.namespace) == ("rsp", "/ns")
        assert fp.only_processes(got).nodes == [node]

    def test_packages_that_were_not_built_are_named(self):
        shown = fp.ForeignMap(root="", packages={"p": "p", "q": "q"})
        assert lg.merge_live(shown, report_of(built=["p"])).live_not_built == ["q"]

    def test_only_a_wire_with_a_live_end_is_marked(self):
        pub = static_node("pub", fp.Endpoint(fp.PUB, "a", True))
        sub = static_node("sub", fp.Endpoint(fp.SUB, "a", True))
        shown = fp.ForeignMap(root="", nodes=[pub, sub], links=fp.find_links([pub, sub]))
        got = lg.merge_live(shown, report_of(live_node("/pub", publishers=[["/a", STRING], ["/b", STRING]]),
                                             live_node("/sub", subscribers=[["/a", STRING], ["/b", STRING]])))
        assert sorted((l.out_port, l.live) for l in got.links) == [("/b", True), ("a", False)]

    def test_a_node_seen_running_is_not_also_called_missing(self):
        shown = fp.ForeignMap(root="", launch_missing=["robot_state_publisher/robot_state_publisher", "x/container"])
        got = lg.merge_live(shown, report_of(live_node("/robot_state_publisher", publishers=[["/tf", ["t"]]])))
        assert got.live_external == ["robot_state_publisher"]
        assert got.launch_missing == ["x/container"]

    def test_the_static_map_is_not_changed(self):
        node = static_node("sub")
        shown = fp.ForeignMap(root="", nodes=[node])
        lg.merge_live(shown, report_of(live_node("/sub", subscribers=[["/chatter", STRING]])))
        assert node.endpoints == [] and shown.live_file == ""


class TestProbe:
    def test_it_does_not_report_itself_and_merges_snapshots(self):
        class Graph:
            def __init__(self, nodes):
                self.nodes = nodes

            def get_node_names_and_namespaces(self):
                return self.nodes

            def get_publisher_names_and_types_by_node(self, name, namespace):
                return [(f"/{name}_topic", STRING)]

            def get_subscriber_names_and_types_by_node(self, name, namespace):
                raise RuntimeError("the node left")

            get_service_names_and_types_by_node = get_subscriber_names_and_types_by_node
            get_client_names_and_types_by_node = get_subscriber_names_and_types_by_node

        seen = {}
        live_probe.merge_snapshot(seen, Graph([("early", "/"), (live_probe.PROBE_NAME, "/")]))
        live_probe.merge_snapshot(seen, Graph([("late", "/ns")]))
        nodes = live_probe.report(seen)["nodes"]
        assert [n["name"] for n in nodes] == ["/early", "/ns/late"]
        assert nodes[0]["publishers"] == [["/early_topic", STRING]]


PACKAGE_XML = """<package format="3"><name>livepkg</name><version>0.0.1</version><description>d</description>
<maintainer email="a@example.com">a</maintainer><license>MIT</license><export><build_type>ament_python</build_type></export></package>
"""
SETUP_PY = """from setuptools import setup
setup(name='livepkg', version='0.0.1', packages=['livepkg'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/livepkg']),
                  ('share/livepkg', ['package.xml'])],
      entry_points={'console_scripts': ['pub = livepkg.pub:main', 'sub = livepkg.sub:main']})
"""
# the topic is computed, so the code shows no name and only the running system can tell the wire
NODE_PY = """import rclpy
from std_msgs.msg import String
def main():
    rclpy.init()
    node = rclpy.create_node('{name}')
    topic = '/live_' + 'wire'
    node.{create}
    rclpy.spin(node)
"""
LAUNCH_PY = """from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([Node(package='livepkg', executable='pub', name='pub'),
                              Node(package='livepkg', executable='sub', name='sub')])
"""


def _image_ready():
    if shutil.which("docker") is None:
        return False
    try:
        return subprocess.run(["docker", "image", "inspect", lg.IMAGE], capture_output=True, timeout=15).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


@pytest.mark.skipif(not _image_ready(), reason=f"Docker with the {lg.IMAGE} image is not available")
def test_real_build_and_run_find_a_wire_the_code_hides(tmp_path):
    package = tmp_path / "livepkg"
    (package / "livepkg").mkdir(parents=True)
    (package / "resource").mkdir()
    (package / "launch").mkdir()
    (package / "resource" / "livepkg").write_text("")
    (package / "livepkg" / "__init__.py").write_text("")
    (package / "package.xml").write_text(PACKAGE_XML)
    (package / "setup.py").write_text(SETUP_PY)
    (package / "setup.cfg").write_text("[develop]\nscript_dir=$base/lib/livepkg\n[install]\ninstall_scripts=$base/lib/livepkg\n")
    (package / "livepkg" / "pub.py").write_text(
        NODE_PY.format(name="pub", create="create_publisher(String, topic, 10)"))
    (package / "livepkg" / "sub.py").write_text(
        NODE_PY.format(name="sub", create="create_subscription(String, topic, print, 10)"))
    (package / "launch" / "two.launch.py").write_text(LAUNCH_PY)
    before = sorted(str(p) for p in tmp_path.rglob("*"))
    root, launch = str(tmp_path), "livepkg/launch/two.launch.py"
    try:
        report = lg.LiveRun(root, launch, seconds=8).run()
    finally:
        subprocess.run(["docker", "volume", "rm", "-f", lg.volume_name(root)], capture_output=True, timeout=30)
    assert report.built == ["livepkg"] and not report.build_failed
    assert sorted(str(p) for p in tmp_path.rglob("*")) == before    # the sources stayed read-only

    scanned = fp.scan_project(root)
    shown = fp.apply_launch(scanned, launch)
    assert shown.links == []
    merged = lg.merge_live(shown, report)
    assert [(l.out_node.rsplit("/", 1)[-1], l.in_node.rsplit("/", 1)[-1]) for l in merged.links] == [("pub.py", "sub.py")]
    assert merged.live_not_seen == [] and merged.live_not_built == []


class TestWindow:
    @pytest.fixture
    def window(self, tmp_path):
        from ui.foreign_map_window import ForeignMapWindow
        QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        package = tmp_path / "pkg"
        (package / "launch").mkdir(parents=True)
        (package / "package.xml").write_text("<package><name>pkg</name></package>")
        (package / "talker.py").write_text(
            "class T(Node):\n    def __init__(self):\n        super().__init__('talker')\n"
            "        self.create_publisher(String, name_from_param, 10)\n")
        (package / "launch" / "a.launch.py").write_text("Node(package='pkg', executable='talker')\n")
        window = ForeignMapWindow(str(tmp_path))
        window._tasks.wait_all(30000)
        QtWidgets.QApplication.processEvents()
        yield window
        window.close()

    def choose(self, window):
        window.cmb_launch.setCurrentIndex(window.cmb_launch.findData("pkg/launch/a.launch.py"))

    def test_button_needs_a_launch_file(self, window):
        assert not window.btn_live.isEnabled()
        self.choose(window)
        assert window.btn_live.isEnabled()

    def test_nothing_runs_without_the_slider(self, window, monkeypatch):
        self.choose(window)
        monkeypatch.setattr(window, "_confirm_live", lambda launch: False)
        monkeypatch.setattr(lg.LiveRun, "run", lambda *a: pytest.fail("ran without consent"))
        window.toggle_live()
        assert window._live_run is None

    def test_result_reaches_the_map_only_for_that_launch_file(self, window):
        self.choose(window)
        report = lg.LiveReport("pkg/launch/a.launch.py", built=["pkg"],
                               nodes=[live_node("/talker", publishers=[["/real", STRING]]),
                                      live_node("/robot_state_publisher", publishers=[["/tf", ["t"]]])])
        window._live_run = object()
        window._on_live_done(report)
        assert window._live_run is None
        assert "live:/robot_state_publisher" in window._nodes
        assert "2" in window.lbl_summary.text()
        window.cmb_launch.setCurrentIndex(0)
        assert "live:/robot_state_publisher" not in window._nodes

    def test_a_new_wire_is_yellow_and_an_old_one_is_not(self, window):
        from ui.foreign_map_window import _LIVE_COLOR
        self.choose(window)
        window._on_live_done(lg.LiveReport("pkg/launch/a.launch.py", built=["pkg"], nodes=[
            live_node("/talker", publishers=[["/real", STRING]]),
            live_node("/other", subscribers=[["/real", STRING]])]))
        pipe = window._nodes["live:/other"].get_input("/real").view.connected_pipes[0]
        assert tuple(pipe.color[:3]) == _LIVE_COLOR
        assert pipe.pen().color().getRgb()[:3] == _LIVE_COLOR

    def test_builds_are_kept_without_a_yes(self, window, monkeypatch):
        monkeypatch.setattr(QtWidgets.QMessageBox, "question", lambda *a, **kw: QtWidgets.QMessageBox.No)
        monkeypatch.setattr(lg, "remove_builds", lambda: pytest.fail("deleted without a yes"))
        window.remove_live_builds()
        assert window.btn_live_clean.isEnabled()

    def test_deleted_builds_are_counted(self, window):
        window._on_builds_removed(3)
        assert "3" in window.lbl_summary.text() and window.btn_live_clean.isEnabled()

    def test_no_delete_during_a_run(self, window):
        window._live_run = object()
        window._update_live_button()
        assert not window.btn_live_clean.isEnabled()
        window._live_run = None

    def test_a_run_that_showed_nothing_says_so(self, window):
        self.choose(window)
        window._on_live_done(lg.LiveReport("pkg/launch/a.launch.py", built=["pkg"]))
        assert "no nodes appeared" in window.lbl_summary.text()

    def test_a_live_only_node_has_no_file_to_open(self, window):
        self.choose(window)
        window._on_live_done(lg.LiveReport("pkg/launch/a.launch.py", built=["pkg"],
                                           nodes=[live_node("/other", publishers=[["/tf", ["t"]]])]))
        window.open_node(window._nodes["live:/other"])
        assert window._current is None

    def test_error_is_shown_and_the_map_stays(self, window):
        self.choose(window)
        count = len(window._nodes)
        window._live_run = object()
        window._on_live_done(lg.LiveError("nothing_built"))
        assert "No package was built" in window.lbl_summary.text()
        assert len(window._nodes) == count and window.btn_live.text() == "Capture live graph"
