"""
The live graph of a foreign project: build it in a container, start one launch file, see what really runs.

Unlike the rest of the map this RUNS someone else's code, so the container has no network and no
capabilities, sees the sources read-only and nothing else of this computer. Build output stays in a Docker
volume. What the graph shows is added to the static map and never replaces it: a node that exits quickly can
be missed, and a lifecycle node that was not activated has fewer ports. No Qt here.
"""
import hashlib
import json
import os
import re
import shlex
import subprocess
import threading
from dataclasses import dataclass, field, replace
from typing import Dict, List, Optional

from core import foreign_project as fp
from core.foreign_launch import join_namespace

IMAGE = "osrf/ros:humble-desktop"
ROS_SETUP = "/opt/ros/humble/setup.bash"
PROBE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "live_probe.py")
PROBE_SECONDS = 20
BUILD_TIMEOUT = 1500
# Without limits a full build hung the whole Docker VM: colcon starts a package per core and each of them
# compiles on every core, on a VM with half of the RAM.
PARALLEL_PACKAGES = 2
COMPILE_JOBS = 4
MEMORY_SHARE = 0.75
MIN_MEMORY = 2 * 1024 ** 3

_BUILD_EXIT, _BUILT, _LAUNCH_LOG = "STUDIO_BUILD_EXIT", "STUDIO_BUILT", "STUDIO_LAUNCH_LOG"
_TIMEOUT_EXIT = 124


class LiveError(Exception):
    """code: machine code for the UI (it translates it); detail: free text."""
    def __init__(self, code, detail=""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code = code
        self.detail = detail


@dataclass
class LiveReport:
    launch_file: str
    nodes: List[dict] = field(default_factory=list)
    built: List[str] = field(default_factory=list)      # packages the workspace really has
    build_failed: bool = False
    launch_log: List[str] = field(default_factory=list)


# ---------- running ----------

def _project_hash(root: str) -> str:
    return hashlib.sha1(os.path.normcase(os.path.abspath(root)).encode("utf-8")).hexdigest()[:10]


_VOLUME_PREFIX = "studio_live_ws_"


def volume_name(root: str) -> str:
    return f"{_VOLUME_PREFIX}{_project_hash(root)}"


def remove_builds() -> int:
    """Delete the build volumes of all projects, how many were deleted. Only a cache: the next run builds again.
    A volume in use by a running container stays. Volumes are found by name since their folders may be gone."""
    try:
        listed = subprocess.run(["docker", "volume", "ls", "-q", "--filter", f"name={_VOLUME_PREFIX}"],
                                capture_output=True, text=True, timeout=30, **_popen_flags())
        if listed.returncode:
            raise LiveError("no_docker", listed.stderr.strip()[-300:])
        removed = 0
        for name in listed.stdout.split():
            if name.startswith(_VOLUME_PREFIX):     # the filter matches anywhere in the name
                done = subprocess.run(["docker", "volume", "rm", name], capture_output=True, timeout=60, **_popen_flags())
                removed += done.returncode == 0
    except (OSError, subprocess.TimeoutExpired) as e:
        raise LiveError("no_docker", str(e))
    return removed


def container_name(root: str) -> str:
    return f"studio_live_run_{_project_hash(root)}"


def memory_limit(total_bytes: int) -> int:
    return max(MIN_MEMORY, int(total_bytes * MEMORY_SHARE))


def run_script(launch_rel: str, seconds: float = PROBE_SECONDS, build_timeout: int = BUILD_TIMEOUT) -> str:
    """The probe starts before the launch file, otherwise it misses a node that finishes quickly."""
    launch = shlex.quote(f"/src/{launch_rel}")
    return "\n".join((
        f"source {ROS_SETUP} || exit 3",
        "cd /ws",
        f"timeout -k 10 {build_timeout} colcon build --base-paths /src --continue-on-error "
        f"--event-handlers console_direct- --parallel-workers {PARALLEL_PACKAGES} "
        "--cmake-args -DBUILD_TESTING=OFF",
        f"echo {_BUILD_EXIT} $?",
        # colcon writes this marker only for a package that finished; a failed one can still have a folder
        f'echo {_BUILT} $(for f in install/*/share/colcon-core/packages/*; do [ -e "$f" ] && basename "$f"; done)',
        "[ -f install/setup.bash ] || exit 0",
        "source install/setup.bash",
        f'python3 -u -c "$0" {seconds:g} & probe=$!',
        "sleep 2",
        f"ros2 launch {launch} > /tmp/launch.log 2>&1 & launch=$!",
        "wait $probe",
        "kill -INT $launch 2>/dev/null",
        "sleep 1",
        f"echo {_LAUNCH_LOG}",
        "tail -n 20 /tmp/launch.log",
    ))


def _popen_flags() -> dict:
    return {"creationflags": getattr(subprocess, "CREATE_NO_WINDOW", 0)} if os.name == "nt" else {}


def docker_memory() -> int:
    """Memory of the Docker VM; also the check that the engine answers at all."""
    try:
        out = subprocess.run(["docker", "info", "--format", "{{.MemTotal}}"], capture_output=True, text=True,
                             timeout=20, **_popen_flags())
    except (OSError, subprocess.TimeoutExpired) as e:
        raise LiveError("no_docker", str(e))
    if out.returncode or not out.stdout.strip().isdigit():
        raise LiveError("no_docker", out.stderr.strip()[-300:])
    return int(out.stdout.strip())


class LiveRun:
    """One build and one launch in a throwaway container. run() blocks; stop() may come from another thread."""

    def __init__(self, root: str, launch_rel: str, seconds: float = PROBE_SECONDS, build_timeout: int = BUILD_TIMEOUT):
        self.root = os.path.abspath(root)
        self.launch_rel = launch_rel
        self.seconds = seconds
        self.build_timeout = build_timeout
        self.container = container_name(self.root)
        self._proc = None
        self._stopped_by = None
        self._lock = threading.Lock()

    def argv(self, memory_bytes: int) -> List[str]:
        with open(PROBE_PATH, encoding="utf-8") as f:
            probe = f.read()
        return ["docker", "run", "--rm", "--name", self.container,
                "--network", "none", "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
                "--pids-limit", "4096", "--memory", str(memory_bytes), "--memory-swap", str(memory_bytes),
                "-e", f"MAKEFLAGS=-j{COMPILE_JOBS}", "-e", "ROS_LOCALHOST_ONLY=1",
                "-v", f"{self.root}:/src:ro", "-v", f"{volume_name(self.root)}:/ws",
                IMAGE, "bash", "-c", run_script(self.launch_rel, self.seconds, self.build_timeout), probe]

    def _remove_container(self):
        try:
            subprocess.run(["docker", "rm", "-f", self.container], capture_output=True, timeout=30, **_popen_flags())
        except (OSError, subprocess.TimeoutExpired):
            pass

    def _halt(self, reason):
        with self._lock:
            if self._stopped_by is None:
                self._stopped_by = reason
            proc = self._proc
        self._remove_container()
        if proc is not None and proc.poll() is None:
            proc.kill()     # the client of a hung engine does not exit by itself

    def stop(self):
        self._halt("cancelled")

    def run(self, emit=lambda line: None) -> LiveReport:
        memory = memory_limit(docker_memory())
        self._remove_container()      # left over from a run that a crash did not let finish
        with self._lock:
            if self._stopped_by:
                raise LiveError(self._stopped_by)
            self._proc = subprocess.Popen(self.argv(memory), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                          text=True, encoding="utf-8", errors="replace", **_popen_flags())
        watchdog = threading.Timer(self.build_timeout + self.seconds + 120, self._halt, ("timeout",))
        watchdog.daemon = True
        watchdog.start()
        try:
            report, build_exit = self._read(self._proc.stdout, emit)
            code = self._proc.wait()
        finally:
            watchdog.cancel()
        if self._stopped_by:
            raise LiveError(self._stopped_by)
        if build_exit == _TIMEOUT_EXIT:
            raise LiveError("timeout")
        if build_exit is None:
            raise LiveError("docker_failed", f"exit {code}")
        if not report.built:
            raise LiveError("nothing_built")
        return report

    def _read(self, lines, emit):
        report = LiveReport(self.launch_rel)
        build_exit, in_launch_log = None, False
        for line in lines:
            line = line.rstrip("\r\n")
            if in_launch_log:
                report.launch_log.append(line)
                continue
            elif line.startswith(_LAUNCH_LOG):
                in_launch_log = True
                continue
            elif line.startswith(_BUILD_EXIT):
                value = line.split()[-1]
                build_exit = int(value) if value.isdigit() else -1
                report.build_failed = build_exit != 0
                continue
            elif line.startswith(_BUILT):
                report.built = line.split()[1:]
                continue
            elif build_exit is not None and line.startswith('{"nodes"'):
                report.nodes = _parse_nodes(line)
                continue
            emit(line)
        return report, build_exit


def _parse_nodes(line: str) -> List[dict]:
    try:
        nodes = json.loads(line).get("nodes", [])
    except ValueError:
        return []
    return nodes if isinstance(nodes, list) else []


# ---------- what is worth showing ----------

_HELPER_NODE = re.compile(r"^/(?:.*/)?(?:launch_ros_\d+|_ros2cli\w*|transform_listener_impl_\w+|_\w*)$")
_NOISE_TOPICS = {"/rosout", "/parameter_events"}
_AUTO_SUFFIXES = ("/describe_parameters", "/get_parameter_types", "/get_parameters", "/list_parameters",
                  "/set_parameters", "/set_parameters_atomically", "/change_state", "/get_available_states",
                  "/get_available_transitions", "/get_state", "/get_transition_graph", "/transition_event",
                  "/_container/list_nodes", "/_container/load_node", "/_container/unload_node")
_ACTION_MARK = "/_action/"
_ACTION_GOAL = "/_action/send_goal"
_LIVE_KINDS = {"publishers": fp.PUB, "subscribers": fp.SUB, "services": fp.SERVICE, "clients": fp.CLIENT}
_ACTION_KINDS = {fp.SERVICE: fp.ACTION_SERVER, fp.CLIENT: fp.ACTION_CLIENT}


def _ports(node: dict):
    """(kind, name, type) of one live node. An action is three services and two topics on the wire: one port here."""
    for key, kind in _LIVE_KINDS.items():
        for entry in node.get(key, []):
            name, types = entry[0], entry[1]
            msg_type = types[0] if types else ""
            if name in _NOISE_TOPICS:
                continue
            if _ACTION_MARK not in name:
                yield kind, name, msg_type
            elif name.endswith(_ACTION_GOAL) and kind in _ACTION_KINDS:
                yield _ACTION_KINDS[kind], name[:-len(_ACTION_GOAL)], msg_type.replace("_SendGoal", "")


def visible_nodes(nodes: List[dict]) -> Dict[str, list]:
    """
    Full node name -> its ports, without what every node has. A port that ROS creates by itself (parameters,
    lifecycle, container services) stays only if another node really talks to it: that is a real connection.
    """
    kept = {n["name"]: list(_ports(n)) for n in nodes if not _HELPER_NODE.match(n.get("name", ""))}
    seen_at: Dict[tuple, set] = {}
    for name, ports in kept.items():
        for kind, port, _type in ports:
            seen_at.setdefault((kind, port), set()).add(name)
    pairs = {**fp.LINK_PAIRS, **{v: k for k, v in fp.LINK_PAIRS.items()}}

    def used_by_another(name, kind, port):
        return bool(seen_at.get((pairs[kind], port), set()) - {name})

    return {name: [p for p in ports if not p[1].endswith(_AUTO_SUFFIXES) or used_by_another(name, p[0], p[1])]
            for name, ports in kept.items()}


# ---------- adding it to the map ----------

def _static_full_name(node: fp.ForeignNode) -> str:
    return join_namespace(node.namespace, node.ros_name or node.name)


def merge_live(shown: fp.ForeignMap, report: LiveReport) -> fp.ForeignMap:
    """The map plus what was seen running. The static part stays: absence from the live graph proves nothing."""
    live = visible_nodes(report.nodes)
    matches = {n.id: _static_full_name(n) for n in shown.nodes if _static_full_name(n) in live}
    matches.update(_match_by_ports(shown.nodes, live, matches))
    nodes = []
    for node in shown.nodes:
        full = matches.get(node.id)
        if full is None:
            nodes.append(node)
            continue
        known = {(e.kind, node.key(e)) for e in node.endpoints}
        added = [fp.Endpoint(kind, name, True, msg_type, live=True)
                 for kind, name, msg_type in live[full] if (kind, name) not in known]
        short = full.rpartition("/")[2]
        nodes.append(replace(node, name=short, ros_name=short, endpoints=[*node.endpoints, *added]))
    used = set(matches.values())
    external = [_live_only_node(full, ports) for full, ports in live.items() if full not in used]
    nodes += external
    links = fp.find_links(nodes)
    # "started, but no code here" and "seen running" about one node read as a contradiction: one line says both
    external_names = {n.name for n in external}
    return replace(shown, nodes=nodes, links=links, live_file=report.launch_file, live_seen=len(live),
                   live_new_links=len(links) - len(shown.links),
                   live_external=sorted(external_names),
                   launch_missing=[m for m in shown.launch_missing if m.rsplit("/", 1)[-1] not in external_names],
                   live_not_seen=[n.name for n in shown.nodes if n.id not in matches],
                   live_not_built=sorted(set(shown.packages) - set(report.built)))


def _match_by_ports(nodes: List[fp.ForeignNode], live: Dict[str, list], taken: Dict[str, str]) -> Dict[str, str]:
    """
    A node whose name the code does not show (it is built at runtime or passed to a constructor) is shown under
    its file name. It is the same as a live node only if every port known from the code is there, and only if
    neither side has another candidate. Otherwise they stay two nodes: a duplicate is visible, a wrong merge is not.
    """
    free = {full: {(kind, name) for kind, name, _type in ports}
            for full, ports in live.items() if full not in taken.values()}
    candidates = {}
    for node in nodes:
        known = {(e.kind, node.key(e)) for e in node.endpoints if e.resolved}
        if node.id not in taken and not node.ros_name and known:
            candidates[node.id] = [full for full, ports in free.items() if known <= ports]
    claimed = [found[0] for found in candidates.values() if len(found) == 1]
    return {node_id: found[0] for node_id, found in candidates.items()
            if len(found) == 1 and claimed.count(found[0]) == 1}


def _live_only_node(full: str, ports: list) -> fp.ForeignNode:
    """A running node with no source found in this folder, such as one from an installed package."""
    namespace, _, name = full.rpartition("/")
    return fp.ForeignNode(id=fp.LIVE_ID_PREFIX + full, name=name, package="", language="", file="", ros_name=name,
                          namespace=namespace, role=fp.ROLE_LIVE,
                          endpoints=[fp.Endpoint(kind, port, True, msg_type, live=True)
                                     for kind, port, msg_type in ports])
