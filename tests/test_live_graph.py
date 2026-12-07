"""The live graph: the container is locked down, its result is added to the map and failures are not hidden."""
import io
import os
import re
import shlex
import shutil
import subprocess
from dataclasses import replace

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

    def test_terminal_colors_do_not_reach_the_log(self, tmp_path, fake_docker):
        report, _ = self.run(tmp_path, fake_docker, "STUDIO_BUILD_EXIT 0\nSTUDIO_BUILT p\nSTUDIO_LAUNCH_LOG\n"
                             "\x1b[34m\x1b[1mManaged nodes are active\x1b[0m\x1b[0m\n")
        assert report.launch_log == ["Managed nodes are active"]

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


class TestDependencies:
    @pytest.fixture
    def docker_state(self, monkeypatch):
        """Records every docker call; each container answers with the next code from state['codes']."""
        state = {"image": False, "commit": True, "codes": [0, 0], "calls": [], "popens": []}
        run_output = "STUDIO_BUILD_EXIT 0\nSTUDIO_BUILT p\n"

        def fake_run(argv, **kw):
            state["calls"].append(argv)
            code = 0
            if argv[1:3] == ["image", "inspect"]:
                code = 0 if state["image"] else 1
            elif argv[1] == "commit":
                code = 0 if state["commit"] else 1
            return subprocess.CompletedProcess(argv, code, stdout=str(8 * 1024 ** 3), stderr="")

        def fake_popen(argv, **kw):
            state["popens"].append(argv)
            return FakeProc(run_output if "--network" in argv else "installing\n", state["codes"][len(state["popens"]) - 1])

        monkeypatch.setattr(lg.subprocess, "run", fake_run)
        monkeypatch.setattr(lg.subprocess, "Popen", fake_popen)
        return state

    def commits(self, state):
        return [c[-1] for c in state["calls"] if c[1] == "commit"]

    def test_dependencies_then_build_in_the_image_with_them(self, tmp_path, docker_state):
        report = lg.LiveRun(str(tmp_path), "a.py").run()
        tag = lg.deps_tag(str(tmp_path))
        deps, build = docker_state["popens"]
        assert "--network" not in deps and "rosdep install" in deps[-1]
        assert self.commits(docker_state) == [tag]
        assert tag in build and lg.IMAGE not in build
        assert not report.deps_failed

    def test_only_the_dependency_step_has_network(self, tmp_path, docker_state):
        lg.LiveRun(str(tmp_path), "a.py").run()
        deps, build = docker_state["popens"]
        assert build[build.index("--network") + 1] == "none" and "--cap-drop" in build
        assert f"{tmp_path}:/src:ro" in deps    # the sources are read-only there too
        assert not any(m.endswith(":/ws") for m in deps)

    def test_the_dependency_step_does_not_run_project_code(self):
        script = lg.deps_script()
        assert "colcon" not in script and "ros2 " not in script and "/src/" not in script

    def test_tests_dependencies_are_not_installed(self):
        assert "-t test" not in lg.deps_script() and "-t exec" in lg.deps_script()

    def test_a_ready_image_is_not_made_again(self, tmp_path, docker_state):
        docker_state["image"] = True
        docker_state["codes"] = [0]
        lg.LiveRun(str(tmp_path), "a.py").run()
        assert len(docker_state["popens"]) == 1 and self.commits(docker_state) == []

    def test_a_failure_is_reported_and_not_cached(self, tmp_path, docker_state):
        docker_state["codes"] = [1, 0]
        report = lg.LiveRun(str(tmp_path), "a.py").run()
        tag = lg.deps_tag(str(tmp_path))
        assert report.deps_failed and self.commits(docker_state) == [f"{tag}-partial"]
        assert f"{tag}-partial" in docker_state["popens"][1]

    def test_a_failed_commit_falls_back_to_the_base_image(self, tmp_path, docker_state):
        docker_state["commit"] = False
        lg.LiveRun(str(tmp_path), "a.py").run()
        assert lg.IMAGE in docker_state["popens"][1]

    def test_tag_follows_package_xml_only(self, tmp_path):
        (tmp_path / "p").mkdir()
        (tmp_path / "p" / "package.xml").write_text("<a/>")
        first = lg.deps_tag(str(tmp_path))
        (tmp_path / "p" / "code.py").write_text("x")
        assert lg.deps_tag(str(tmp_path)) == first
        (tmp_path / "p" / "package.xml").write_text("<b/>")
        assert lg.deps_tag(str(tmp_path)) != first

    def test_tag_is_valid_for_docker(self, tmp_path):
        assert re.fullmatch(r"[a-z0-9-]+:[a-z0-9]+", lg.deps_tag(str(tmp_path)))

    def test_deps_failure_reaches_the_summary(self):
        got = lg.merge_live(fp.ForeignMap(root=""), lg.LiveReport("a.py", deps_failed=True))
        assert got.live_deps_failed


class TestLaunchArguments:
    def test_parsed_with_quotes(self):
        assert lg.parse_launch_args("map:=/src/a.yaml  name:='a b'") == ["map:=/src/a.yaml", "name:=a b"]

    def test_empty(self):
        assert lg.parse_launch_args("") == [] and lg.parse_launch_args("   ") == []

    @pytest.mark.parametrize("text", ["map", "--evil", ":=x", "a:=b; rm", "'unclosed"])
    def test_anything_else_is_refused(self, text):
        with pytest.raises(ValueError):
            lg.parse_launch_args(text)

    def test_a_value_cannot_break_out_of_the_command(self):
        args = lg.parse_launch_args("""map:='$(boom); rm -rf /'""")
        line = next(s for s in lg.run_script("a.py", launch_args=args).splitlines() if s.startswith("ros2 launch"))
        assert shlex.split(line)[:4] == ["ros2", "launch", "/src/a.py", "map:=$(boom); rm -rf /"]

    def test_they_reach_the_container(self, tmp_path):
        argv = lg.LiveRun(str(tmp_path), "a.py", launch_args=["map:=/src/m.yaml"]).argv(1024 ** 3)
        assert "ros2 launch /src/a.py map:=/src/m.yaml >" in argv[-2]

    def test_a_missing_argument_is_named(self):
        line = "[ERROR] [launch]: Included launch description missing required argument 'map' (description: 'x'), given: []"
        got = lg.merge_live(fp.ForeignMap(root=""), lg.LiveReport("a.py", launch_log=[line, line]))
        assert got.live_missing_args == ["map"]


def unknown(kind, text):
    return fp.Endpoint(kind, text, False)


def merged_ports(node, *live):
    got = lg.merge_live(fp.ForeignMap(root="", nodes=[node]), report_of(live_node(f"/{node.name}", **dict(live))))
    return [(e.kind, e.name, e.resolved, e.original) for e in got.nodes[0].endpoints]


class TestUnknownPortsGetLiveNames:
    def test_by_a_name_in_the_code_text_the_longest_wins(self):
        # nav2 map_server: load_map also contains map, both are live services
        node = static_node("map_server", unknown(fp.SERVICE, "service_prefix + load_map_service_name_"))
        got = merged_ports(node, ("services", [["/map_server/load_map", ["t"]], ["/map_server/map", ["t"]]]))
        assert (fp.SERVICE, "/map_server/load_map", True, "service_prefix + load_map_service_name_") in got
        assert all(name != "service_prefix + load_map_service_name_" for _k, name, _r, _o in got)

    def test_one_left_on_each_side(self):
        # nav2 map_server: '? topic_name' and /map
        node = static_node("map_server", unknown(fp.PUB, "topic_name"))
        assert merged_ports(node, ("publishers", [["/map", ["t"]]])) == [(fp.PUB, "/map", True, "topic_name")]

    def test_both_rules_together(self):
        node = static_node("map_server", unknown(fp.SERVICE, "prefix + load_map_name_"), unknown(fp.SERVICE, "name_"))
        got = merged_ports(node, ("services", [["/map_server/load_map", ["t"]], ["/map_server/map", ["t"]],
                                               ["/map_server/change_state", ["t"]]]))
        assert {(n, o) for _k, n, _r, o in got if o} == {("/map_server/load_map", "prefix + load_map_name_"),
                                                          ("/map_server/map", "name_")}

    def test_two_left_are_not_guessed(self):
        node = static_node("n", unknown(fp.SUB, "a_"), unknown(fp.SUB, "b_"))
        got = merged_ports(node, ("subscribers", [["/x", ["t"]], ["/y", ["t"]]]))
        assert sum(not r for _k, _n, r, _o in got) == 2

    def test_one_unknown_and_two_live_are_not_guessed(self):
        node = static_node("n", unknown(fp.SUB, "topic_"))
        got = merged_ports(node, ("subscribers", [["/x", ["t"]], ["/y", ["t"]]]))
        assert (fp.SUB, "topic_", False, "") in got

    def test_ports_ros_makes_itself_do_not_count(self):
        node = static_node("n", unknown(fp.SERVICE, "name_"))
        got = merged_ports(node, ("services", [["/n/x", ["t"]], ["/n/change_state", ["t"]]]),
                           ("clients", [["/other/change_state", ["t"]]]))
        assert (fp.SERVICE, "/n/x", True, "name_") in got

    def test_another_kind_is_never_taken(self):
        node = static_node("n", unknown(fp.PUB, "map_topic_"))
        got = merged_ports(node, ("subscribers", [["/map", ["t"]]]))
        assert (fp.PUB, "map_topic_", False, "") in got

    def test_a_short_name_is_not_matched_by_text(self):
        node = static_node("n", unknown(fp.SUB, "go_topic_"), unknown(fp.SUB, "other_"))
        got = merged_ports(node, ("subscribers", [["/go", ["t"]], ["/z", ["t"]]]))
        assert sum(not r for _k, _n, r, _o in got) == 2

    def test_a_port_the_code_names_elsewhere_is_one_port(self):
        # nav2 controller_server: 'speed_limit' and '? speed_limit_topic'
        node = static_node("n", fp.Endpoint(fp.SUB, "speed_limit", True), unknown(fp.SUB, "speed_limit_topic"))
        assert merged_ports(node, ("subscribers", [["/speed_limit", ["t"]]])) == [(fp.SUB, "speed_limit", True, "")]

    def test_a_resolved_port_gets_its_wire(self):
        pub = static_node("pub", unknown(fp.PUB, "topic_name"))
        sub = static_node("sub", fp.Endpoint(fp.SUB, "/map", True))
        got = lg.merge_live(fp.ForeignMap(root="", nodes=[pub, sub]),
                            report_of(live_node("/pub", publishers=[["/map", ["t"]]]), live_node("/sub", subscribers=[["/map", ["t"]]])))
        assert [(l.out_node, l.in_node, l.live) for l in got.links] == [("pub.py", "sub.py", True)]


class TestLifecycleManagement:
    def make(self):
        manager = static_node("manager", fp.Endpoint(fp.CLIENT, "/n/change_state", True),
                              fp.Endpoint(fp.CLIENT, "/n/get_state", True), fp.Endpoint(fp.SERVICE, "manage_nodes", True))
        node = static_node("n", fp.Endpoint(fp.SERVICE, "/n/change_state", True), fp.Endpoint(fp.SERVICE, "~/get_state", True),
                           fp.Endpoint(fp.PUB, "chatter", True), fp.Endpoint(fp.PUB, "/n/transition_event", True))
        node.ros_name = "n"
        nodes = [manager, node]
        return fp.ForeignMap(root="", nodes=nodes, links=fp.find_links(nodes))

    def test_management_wires_and_ports_go(self):
        shown = self.make()
        assert len(shown.links) == 2
        got = fp.without_lifecycle_management(shown)
        assert got.links == []
        assert [e.name for n in got.nodes for e in n.endpoints] == ["manage_nodes", "chatter", "/n/transition_event"]

    def test_other_wires_stay(self):
        shown = self.make()
        listener = static_node("listener", fp.Endpoint(fp.SUB, "chatter", True))
        nodes = [*shown.nodes, listener]
        got = fp.without_lifecycle_management(replace(shown, nodes=nodes, links=fp.find_links(nodes)))
        assert [(l.out_node, l.in_node) for l in got.links] == [("n.py", "listener.py")]

    def test_a_name_that_only_ends_alike_stays(self):
        node = static_node("n", fp.Endpoint(fp.SERVICE, "exchange_state", True))
        assert fp.without_lifecycle_management(fp.ForeignMap(root="", nodes=[node])).nodes[0].endpoints

    def test_the_original_map_is_not_changed(self):
        shown = self.make()
        fp.without_lifecycle_management(shown)
        assert len(shown.links) == 2 and len(shown.nodes[0].endpoints) == 3


class TestSrcPaths:
    @pytest.fixture
    def project(self, tmp_path):
        (tmp_path / "outer" / "maps").mkdir(parents=True)
        (tmp_path / "outer" / "maps" / "world.yaml").write_text("x")
        return str(tmp_path)

    def test_an_existing_file_passes(self, project):
        assert lg.missing_src_paths(["map:=/src/outer/maps/world.yaml"], project) == []

    def test_a_missing_file_gets_the_only_candidate(self, project):
        # the real mistake: a path written for the inner folder while the outer one is open
        assert lg.missing_src_paths(["map:=/src/maps/world.yaml"], project) == [
            ("/src/maps/world.yaml", "/src/outer/maps/world.yaml")]

    def test_two_candidates_are_not_guessed(self, project, tmp_path):
        (tmp_path / "other").mkdir()
        (tmp_path / "other" / "world.yaml").write_text("x")
        assert lg.missing_src_paths(["map:=/src/world.yaml"], project) == [("/src/world.yaml", "")]

    def test_no_candidate(self, project):
        assert lg.missing_src_paths(["map:=/src/none.yaml"], project) == [("/src/none.yaml", "")]

    @pytest.mark.parametrize("arg", ["use_sim_time:=true", "map:=/opt/ros/humble/share/m.yaml", "map:=/ws/install/m.yaml"])
    def test_other_values_are_not_checked(self, project, arg):
        assert lg.missing_src_paths([arg], project) == []


class TestLaunchErrors:
    def test_errors_come_from_the_whole_log(self):
        script = lg.run_script("a.py")
        assert script.index("grep -cE") < script.index("STUDIO_LAUNCH_LOG")
        assert f"head -n {lg.MAX_LAUNCH_ERRORS}" in script

    @pytest.mark.parametrize("line,expected", [
        ("[container-1] [ERROR] [179.5] [map_io]: Failed to load", "map_io: Failed to load"),
        ("[container-1] [FATAL] [179.5] [map_server]: No error state", "map_server: No error state"),
        ("[ERROR] [launch]: Caught exception", "launch: Caught exception"),
        ("[ERROR] plain text", "plain text")])
    def test_first_error_is_readable(self, line, expected):
        assert lg.first_error(["[INFO] [x]: fine", line, "[ERROR] [y]: later"]) == expected

    def test_a_long_error_is_cut(self):
        assert len(lg.first_error(["[ERROR] [a]: " + "x" * 500])) == 200

    def test_no_errors(self):
        assert lg.first_error([]) == "" and lg.first_error(["[INFO] [a]: fine"]) == ""

    def test_read_from_the_run(self, tmp_path, fake_docker):
        fake_docker["text"] = ("STUDIO_BUILD_EXIT 0\nSTUDIO_BUILT p\nSTUDIO_ERROR_COUNT 7\n[ERROR] [a]: one\n"
                               "[FATAL] [b]: two\nSTUDIO_LAUNCH_LOG\n[INFO] tail\n")
        lines = []
        report = lg.LiveRun(str(tmp_path), "a.py").run(lines.append)
        assert report.error_count == 7 and report.launch_errors == ["[ERROR] [a]: one", "[FATAL] [b]: two"]
        assert report.launch_log == ["[INFO] tail"] and lines == []

    def test_they_reach_the_map(self):
        got = lg.merge_live(fp.ForeignMap(root=""), lg.LiveReport("a.py", error_count=2, launch_errors=["[ERROR] [a]: b"]))
        assert (got.live_error_count, got.live_first_error) == (2, "a: b")


class TestFakeTransforms:
    def test_off_by_default(self):
        assert "static_transform_publisher" not in lg.run_script("a.py")

    def test_they_start_before_the_launch_file(self):
        script = lg.run_script("a.py", fake_tf=True)
        assert script.index("--frame-id map --child-frame-id odom") < script.index("ros2 launch")
        assert "--frame-id odom --child-frame-id base_link" in script

    def test_their_nodes_stay_off_the_map(self):
        got = lg.visible_nodes([live_node(f"/{lg.FAKE_TF_PREFIX}0", publishers=[["/tf_static", ["t"]]]),
                                live_node("/real", subscribers=[["/tf_static", ["t"]]])])
        assert list(got) == ["/real"]

    def test_the_map_says_they_were_used(self, tmp_path, fake_docker):
        fake_docker["text"] = "STUDIO_BUILD_EXIT 0\nSTUDIO_BUILT p\n"
        report = lg.LiveRun(str(tmp_path), "a.py", fake_tf=True).run()
        assert lg.merge_live(fp.ForeignMap(root=""), report).live_fake_tf


class TestRemoveBuilds:
    def fake(self, monkeypatch, listing="", in_use=(), list_code=0, images=""):
        calls = []

        def run(argv, **kw):
            calls.append(argv)
            if argv[:3] == ["docker", "volume", "ls"]:
                return subprocess.CompletedProcess(argv, list_code, stdout=listing, stderr="engine down")
            if argv[:2] == ["docker", "images"]:
                return subprocess.CompletedProcess(argv, 0, stdout=images, stderr="")
            return subprocess.CompletedProcess(argv, 1 if argv[-1] in in_use else 0, stdout="", stderr="")
        monkeypatch.setattr(lg.subprocess, "run", run)
        return calls

    def test_only_our_volumes_go(self, monkeypatch):
        calls = self.fake(monkeypatch, "studio_live_ws_a\nmy_studio_live_ws_data\nstudio_live_ws_b\n")
        assert lg.remove_builds() == 2
        assert [c[-1] for c in calls if c[:3] == ["docker", "volume", "rm"]] == ["studio_live_ws_a", "studio_live_ws_b"]

    def test_dependency_images_go_too(self, monkeypatch):
        calls = self.fake(monkeypatch, images=f"{lg.DEPS_REPOSITORY}:abc\n{lg.DEPS_REPOSITORY}:abc-partial\nother:1\n")
        assert lg.remove_builds() == 2
        assert [c[-1] for c in calls if c[:2] == ["docker", "rmi"]] == [f"{lg.DEPS_REPOSITORY}:abc",
                                                                       f"{lg.DEPS_REPOSITORY}:abc-partial"]

    def test_a_volume_in_use_is_not_counted(self, monkeypatch):
        self.fake(monkeypatch, "studio_live_ws_a\nstudio_live_ws_b\n", in_use=("studio_live_ws_a",))
        assert lg.remove_builds() == 1

    def test_no_docker(self, monkeypatch):
        self.fake(monkeypatch, list_code=1)
        with pytest.raises(lg.LiveError) as caught:
            lg.remove_builds()
        assert caught.value.code == "no_docker"


class TestVisibleNodes:
    def test_the_bond_heartbeat_is_not_a_connection(self):
        # Nav2: 8 nodes on /bond gave 64 wires of everyone to everyone
        got = lg.visible_nodes([live_node("/a", publishers=[["/bond", ["bond/msg/Status"]]],
                                          subscribers=[["/bond", ["bond/msg/Status"]]])])
        assert got == {"/a": []}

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
def test_real_build_and_run_find_a_wire_the_code_hides(tmp_path, monkeypatch):
    monkeypatch.setattr(lg.LiveRun, "_prepare_image", lambda self, memory, emit: (lg.IMAGE, False))  # tests stay offline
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

    def dialog(self, **kw):
        from ui.foreign_map_window import LiveRunDialog
        return LiveRunDialog("t", "text", "hint", **kw)

    def test_a_bad_argument_keeps_the_dialog_open(self, window):
        dialog = self.dialog()
        dialog.ed_args.setText("no_value")
        dialog.slider.setValue(100)
        dialog.accept()
        assert dialog.result() != QtWidgets.QDialog.Accepted
        assert dialog.slider.value() == 0 and "no_value" in dialog.lbl_error.text()

    def test_a_missing_file_keeps_the_dialog_open_and_suggests(self, window, tmp_path):
        (tmp_path / "maps").mkdir()
        (tmp_path / "maps" / "world.yaml").write_text("x")
        dialog = self.dialog(root=str(tmp_path))
        dialog.ed_args.setText("map:=/src/world.yaml")
        dialog.slider.setValue(100)
        dialog.accept()
        assert dialog.result() != QtWidgets.QDialog.Accepted and dialog.slider.value() == 0
        assert "/src/maps/world.yaml" in dialog.lbl_error.text()
        dialog.ed_args.setText("map:=/src/maps/world.yaml")
        dialog.accept()
        assert dialog.result() == QtWidgets.QDialog.Accepted

    def test_the_window_gives_the_dialog_its_folder(self, window, monkeypatch):
        from ui import foreign_map_window as module
        seen = []

        def run(dialog):
            seen.append(dialog.root)
            return QtWidgets.QDialog.Rejected
        monkeypatch.setattr(module.LiveRunDialog, "exec", run)
        window._confirm_live("x.py")
        assert seen == [window.root]

    def test_errors_of_the_run_are_in_the_summary(self, window):
        self.choose(window)
        window._on_live_done(lg.LiveReport("pkg/launch/a.launch.py", built=["pkg"], error_count=7,
                                           nodes=[live_node("/talker")], launch_errors=["[ERROR] [map_io]: Failed"]))
        text = window.lbl_summary.text()
        assert "errors (7)" in text and "map_io: Failed" in text

    def test_lifecycle_box_hides_management_wires_and_counts_them(self, window):
        self.choose(window)
        window._on_live_done(lg.LiveReport("pkg/launch/a.launch.py", built=["pkg"], nodes=[
            live_node("/talker", services=[["/talker/change_state", ["t"]]]),
            live_node("/manager", clients=[["/talker/change_state", ["t"]]])]))
        assert window._shown().links
        window.chk_hide_lifecycle.setChecked(True)
        assert window._shown().links == []
        assert "Lifecycle management wires hidden: 1" in window.lbl_summary.text()

    def test_a_resolved_port_says_where_its_name_came_from(self, window):
        endpoint = fp.Endpoint(fp.PUB, "/map", True, live=True, original="topic_name")
        assert "in the code: topic_name" in window._tooltip(static_node("n", endpoint))

    def test_a_clean_run_shows_no_error_line(self, window):
        self.choose(window)
        window._on_live_done(lg.LiveReport("pkg/launch/a.launch.py", built=["pkg"], nodes=[live_node("/talker")]))
        assert "errors (" not in window.lbl_summary.text()

    def test_good_arguments_are_accepted(self, window):
        dialog = self.dialog()
        dialog.ed_args.setText("map:=/src/m.yaml")
        dialog.accept()
        assert dialog.result() == QtWidgets.QDialog.Accepted and dialog.launch_args == ["map:=/src/m.yaml"]

    def test_dialog_warns_and_transforms_are_off_by_default(self, window):
        dialog = self.dialog()
        assert not dialog.chk_fake_tf.isChecked() and dialog.ed_args.text() == ""

    def test_settings_are_remembered_for_that_launch_file(self, window, monkeypatch):
        from ui import foreign_map_window as module
        seen = []

        def run(dialog):
            seen.append((dialog.ed_args.text(), dialog.chk_fake_tf.isChecked()))
            dialog.ed_args.setText("a:=1")
            dialog.chk_fake_tf.setChecked(True)
            dialog.accept()
            return dialog.result()
        monkeypatch.setattr(module.LiveRunDialog, "exec", run)
        assert window._confirm_live("x.py") == (["a:=1"], True)
        window._confirm_live("x.py")
        window._confirm_live("other.py")
        assert seen == [("", False), ("a:=1", True), ("", False)]

    def test_chosen_settings_reach_the_run(self, window, monkeypatch):
        self.choose(window)
        monkeypatch.setattr(window, "_confirm_live", lambda launch: (["a:=1"], True))
        made = {}

        def run(self_run, emit):
            made.update(args=self_run.launch_args, tf=self_run.fake_tf)
            raise lg.LiveError("cancelled")
        monkeypatch.setattr(lg.LiveRun, "run", run)
        window.toggle_live()
        window._tasks.wait_all(5000)
        QtWidgets.QApplication.processEvents()
        assert made == {"args": ["a:=1"], "tf": True}

    def test_summary_names_the_missing_argument_and_the_made_up_transforms(self, window):
        self.choose(window)
        window._on_live_done(lg.LiveReport("pkg/launch/a.launch.py", built=["pkg"], fake_tf=True,
                                           launch_log=["missing required argument 'map' (x)"]))
        text = window.lbl_summary.text()
        assert "it needs arguments: map" in text and "without a real robot" in text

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
