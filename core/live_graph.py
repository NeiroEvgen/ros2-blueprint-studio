"""
The live graph of a foreign project: build it in a container, start one launch file, see what really runs.

Unlike the rest of the map this RUNS someone else's code, so the container has no network and no
capabilities, sees the sources read-only and nothing else of this computer. Build output stays in a Docker
volume. Only the step before it has network: rosdep reads package.xml and installs packages, no project code
runs there, and the result is kept as an image. What the graph shows is added to the static map and never replaces it: a node that exits quickly can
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
ROS_DISTRO = "humble"
ROS_SETUP = f"/opt/ros/{ROS_DISTRO}/setup.bash"
DEPS_REPOSITORY = "studio-live-deps"
DEPS_TIMEOUT = 1800
_DEPENDENCY_TYPES = ("build", "buildtool", "build_export", "buildtool_export", "exec")  # tests are not built
PROBE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "live_probe.py")
PROBE_SECONDS = 20
BUILD_TIMEOUT = 1500
# Without limits a full build hung the whole Docker VM: colcon starts a package per core and each of them
# compiles on every core, on a VM with half of the RAM.
PARALLEL_PACKAGES = 2
COMPILE_JOBS = 4
MEMORY_SHARE = 0.75
MIN_MEMORY = 2 * 1024 ** 3

# Without a robot nothing publishes these, and a costmap then waits forever and holds back the whole bringup.
FAKE_TRANSFORMS = (("map", "odom"), ("odom", "base_link"))
FAKE_TF_PREFIX = "studio_fake_tf_"
_LAUNCH_ARG = re.compile(r"^[A-Za-z_][\w.\-]*:=")
_MISSING_ARGUMENT = re.compile(r"missing required argument '([^']+)'")
_TERMINAL_COLOR = re.compile(r"\x1b\[[0-9;]*m")

_BUILD_EXIT, _BUILT, _LAUNCH_LOG = "STUDIO_BUILD_EXIT", "STUDIO_BUILT", "STUDIO_LAUNCH_LOG"
_ERROR_COUNT = "STUDIO_ERROR_COUNT"
_ERROR_LINE = r"\[(ERROR|FATAL)\]"
MAX_LAUNCH_ERRORS = 30
_ERROR_PARTS = re.compile(r"\[(?:ERROR|FATAL)\]\s*(?:\[[\d.]+\]\s*)?(?:\[([^\]]+)\]:?\s*)?(.*)$")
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
    deps_failed: bool = False                           # rosdep could not install everything
    fake_tf: bool = False                               # the graph depends on transforms Studio made up
    launch_log: List[str] = field(default_factory=list)
    launch_errors: List[str] = field(default_factory=list)  # the first ERROR and FATAL lines of the whole log
    error_count: int = 0


# ---------- running ----------

def _project_hash(root: str) -> str:
    return hashlib.sha1(os.path.normcase(os.path.abspath(root)).encode("utf-8")).hexdigest()[:10]


_VOLUME_PREFIX = "studio_live_ws_"


def volume_name(root: str) -> str:
    return f"{_VOLUME_PREFIX}{_project_hash(root)}"


def deps_tag(root: str) -> str:
    """The image with the dependencies depends only on what the package.xml files say."""
    digest = hashlib.sha1()
    for folder, dirs, files in os.walk(root):
        dirs[:] = sorted(d for d in dirs if d not in fp.SKIP_DIRS)
        if "package.xml" in files:
            path = os.path.join(folder, "package.xml")
            digest.update(os.path.relpath(path, root).replace("\\", "/").encode("utf-8"))
            with open(path, "rb") as f:
                digest.update(f.read())
    return f"{DEPS_REPOSITORY}:{digest.hexdigest()[:12]}"


def deps_script(timeout: int = DEPS_TIMEOUT) -> str:
    types = " ".join(f"-t {kind}" for kind in _DEPENDENCY_TYPES)
    return "\n".join((
        f"source {ROS_SETUP} || exit 3",
        "export DEBIAN_FRONTEND=noninteractive",
        "apt-get update -qq || exit 11",
        f"rosdep update --rosdistro {ROS_DISTRO} || exit 12",
        f"timeout -k 10 {timeout} rosdep install --from-paths /src --ignore-src -r -y --rosdistro {ROS_DISTRO} {types}",
    ))


def _remove_listed(list_argv, remove_argv, prefix) -> int:
    listed = subprocess.run(list_argv, capture_output=True, text=True, timeout=30, **_popen_flags())
    if listed.returncode:
        raise LiveError("no_docker", listed.stderr.strip()[-300:])
    removed = 0
    for name in listed.stdout.split():
        if name.startswith(prefix):     # a filter can match anywhere in the name
            done = subprocess.run([*remove_argv, name], capture_output=True, timeout=120, **_popen_flags())
            removed += done.returncode == 0
    return removed


def remove_builds() -> int:
    """Delete the build volumes and dependency images of all projects, how many were deleted. Only a cache: the
    next run makes them again. What a running container uses stays. Found by name: their folders may be gone."""
    try:
        return (_remove_listed(["docker", "volume", "ls", "-q", "--filter", f"name={_VOLUME_PREFIX}"],
                               ["docker", "volume", "rm"], _VOLUME_PREFIX)
                + _remove_listed(["docker", "images", DEPS_REPOSITORY, "--format", "{{.Repository}}:{{.Tag}}"],
                                 ["docker", "rmi"], f"{DEPS_REPOSITORY}:"))
    except (OSError, subprocess.TimeoutExpired) as e:
        raise LiveError("no_docker", str(e))


def container_name(root: str) -> str:
    return f"studio_live_run_{_project_hash(root)}"


def memory_limit(total_bytes: int) -> int:
    return max(MIN_MEMORY, int(total_bytes * MEMORY_SHARE))


def parse_launch_args(text: str) -> List[str]:
    """'map:=/src/a.yaml use_sim_time:=true' -> a list. ValueError on anything that is not name:=value."""
    args = shlex.split(text or "")
    for arg in args:
        if not _LAUNCH_ARG.match(arg):
            raise ValueError(arg)
    return args


def missing_src_paths(args: List[str], root: str) -> List[tuple]:
    """(path, a suggestion or '') for each value under /src, the project folder in the container, with no file
    behind it. The launch file would start and a node inside it fail, so a part of the map just would not appear.
    A suggestion needs exactly one file of that name in the project: which folder was opened is easy to confuse."""
    missing = []
    for arg in args:
        value = arg.split(":=", 1)[1]
        if value.startswith("/src/") and not os.path.exists(os.path.join(root, *value[5:].split("/"))):
            missing.append((value, _suggest_src_path(root, value.rsplit("/", 1)[-1])))
    return missing


def _suggest_src_path(root: str, name: str) -> str:
    found = []
    for folder, dirs, files in os.walk(root):
        dirs[:] = [d for d in dirs if d not in fp.SKIP_DIRS]
        if name in files:
            found.append(os.path.relpath(os.path.join(folder, name), root).replace("\\", "/"))
    return f"/src/{found[0]}" if len(found) == 1 else ""


def first_error(lines: List[str]) -> str:
    """'[proc-1] [ERROR] [17.5] [map_io]: Failed' -> 'map_io: Failed'. Long lines are cut for the summary."""
    for line in lines:
        match = _ERROR_PARTS.search(line)
        if match:
            who, text = match.groups()
            return f"{who}: {text}"[:200] if who else text[:200]
    return ""


def _fake_tf_lines() -> tuple:
    return tuple(f"ros2 run tf2_ros static_transform_publisher --frame-id {parent} --child-frame-id {child} "
                 f"--ros-args -r __node:={FAKE_TF_PREFIX}{i} > /dev/null 2>&1 &"
                 for i, (parent, child) in enumerate(FAKE_TRANSFORMS))


def run_script(launch_rel: str, seconds: float = PROBE_SECONDS, build_timeout: int = BUILD_TIMEOUT,
               launch_args=(), fake_tf: bool = False) -> str:
    """The probe starts before the launch file, otherwise it misses a node that finishes quickly."""
    launch = " ".join(shlex.quote(part) for part in (f"/src/{launch_rel}", *launch_args))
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
        *(_fake_tf_lines() if fake_tf else ()),
        f"ros2 launch {launch} > /tmp/launch.log 2>&1 & launch=$!",
        "wait $probe",
        "kill -INT $launch 2>/dev/null",
        "sleep 1",
        # the log is long and only its tail is kept: errors are taken from all of it
        f"echo {_ERROR_COUNT} $(grep -cE '{_ERROR_LINE}' /tmp/launch.log)",
        f"grep -E '{_ERROR_LINE}' /tmp/launch.log | head -n {MAX_LAUNCH_ERRORS}",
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

    def __init__(self, root: str, launch_rel: str, seconds: float = PROBE_SECONDS, build_timeout: int = BUILD_TIMEOUT,
                 launch_args=(), fake_tf: bool = False):
        self.root = os.path.abspath(root)
        self.launch_rel = launch_rel
        self.seconds = seconds
        self.build_timeout = build_timeout
        self.launch_args = list(launch_args)
        self.fake_tf = fake_tf
        self.container = container_name(self.root)
        self._proc = None
        self._stopped_by = None
        self._lock = threading.Lock()

    def deps_argv(self, memory_bytes: int) -> List[str]:
        """Network and the default capabilities apt needs. The container stays for `docker commit`."""
        return ["docker", "run", "--name", self.container, "--security-opt", "no-new-privileges",
                "--pids-limit", "4096", "--memory", str(memory_bytes), "--memory-swap", str(memory_bytes),
                "-v", f"{self.root}:/src:ro", IMAGE, "bash", "-c", deps_script()]

    def argv(self, memory_bytes: int, image: str = IMAGE) -> List[str]:
        with open(PROBE_PATH, encoding="utf-8") as f:
            probe = f.read()
        return ["docker", "run", "--rm", "--name", self.container,
                "--network", "none", "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
                "--pids-limit", "4096", "--memory", str(memory_bytes), "--memory-swap", str(memory_bytes),
                "-e", f"MAKEFLAGS=-j{COMPILE_JOBS}", "-e", "ROS_LOCALHOST_ONLY=1",
                "-v", f"{self.root}:/src:ro", "-v", f"{volume_name(self.root)}:/ws",
                image, "bash", "-c",
                run_script(self.launch_rel, self.seconds, self.build_timeout, self.launch_args, self.fake_tf), probe]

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

    def _phase(self, argv, timeout, read):
        """Run one container to its end: (what read returned, exit code). Raises if it was stopped."""
        with self._lock:
            if self._stopped_by:
                raise LiveError(self._stopped_by)
            self._proc = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                          encoding="utf-8", errors="replace", **_popen_flags())
        watchdog = threading.Timer(timeout, self._halt, ("timeout",))
        watchdog.daemon = True
        watchdog.start()
        try:
            result = read(self._proc.stdout)
            code = self._proc.wait()
        finally:
            watchdog.cancel()
        if self._stopped_by:
            raise LiveError(self._stopped_by)
        return result, code

    def _docker_ok(self, *args, timeout=600) -> bool:
        try:
            return subprocess.run(["docker", *args], capture_output=True, timeout=timeout,
                                  **_popen_flags()).returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            return False

    def _prepare_image(self, memory, emit):
        """(image to build in, did rosdep fail). A partial result serves this run but is not trusted next time:
        the failure may have been the network."""
        tag = deps_tag(self.root)
        if self._docker_ok("image", "inspect", tag, timeout=30):
            return tag, False

        def show(lines):
            for line in lines:
                emit(line.rstrip("\r\n"))

        _none, code = self._phase(self.deps_argv(memory), DEPS_TIMEOUT + 120, show)
        target = tag if code == 0 else f"{tag}-partial"
        committed = self._docker_ok("commit", self.container, target)
        self._remove_container()
        return (target if committed else IMAGE), code != 0

    def run(self, emit=lambda line: None) -> LiveReport:
        memory = memory_limit(docker_memory())
        self._remove_container()      # left over from a run that a crash did not let finish
        if self._stopped_by:
            raise LiveError(self._stopped_by)
        image, deps_failed = self._prepare_image(memory, emit)
        (report, build_exit), code = self._phase(self.argv(memory, image), self.build_timeout + self.seconds + 120,
                                                 lambda lines: self._read(lines, emit))
        report.deps_failed = deps_failed
        report.fake_tf = self.fake_tf
        if build_exit == _TIMEOUT_EXIT:
            raise LiveError("timeout")
        if build_exit is None:
            raise LiveError("docker_failed", f"exit {code}")
        if not report.built:
            raise LiveError("nothing_built")
        return report

    def _read(self, lines, emit):
        report = LiveReport(self.launch_rel)
        build_exit, in_launch_log, in_launch_errors = None, False, False
        for line in lines:
            line = _TERMINAL_COLOR.sub("", line.rstrip("\r\n"))
            if in_launch_log:
                report.launch_log.append(line)
                continue
            elif line.startswith(_LAUNCH_LOG):
                in_launch_log, in_launch_errors = True, False
                continue
            elif line.startswith(_ERROR_COUNT):
                value = line.split()[-1]
                report.error_count = int(value) if value.isdigit() else 0
                in_launch_errors = True
                continue
            elif in_launch_errors:
                report.launch_errors.append(line)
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

_HELPER_NODE = re.compile(
    rf"^/(?:.*/)?(?:launch_ros_\d+|_ros2cli\w*|transform_listener_impl_\w+|_\w*|{FAKE_TF_PREFIX}\d+)$")
_NOISE_TOPICS = {"/rosout", "/parameter_events", "/bond"}   # /bond: a heartbeat of everyone to everyone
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
        endpoints = _resolve_unknown(node, live[full])
        known = {(e.kind, node.key(e)) for e in endpoints}
        added = [fp.Endpoint(kind, name, True, msg_type, live=True)
                 for kind, name, msg_type in live[full] if (kind, name) not in known]
        short = full.rpartition("/")[2]
        nodes.append(replace(node, name=short, ros_name=short, endpoints=[*endpoints, *added]))
    used = set(matches.values())
    external = [_live_only_node(full, ports) for full, ports in live.items() if full not in used]
    nodes += external
    links = fp.find_links(nodes)
    # "started, but no code here" and "seen running" about one node read as a contradiction: one line says both
    external_names = {n.name for n in external}
    return replace(shown, nodes=nodes, links=links, live_file=report.launch_file, live_seen=len(live),
                   live_new_links=len(links) - len(shown.links),
                   live_external=sorted(external_names), live_deps_failed=report.deps_failed,
                   live_fake_tf=report.fake_tf, live_missing_args=missing_arguments(report.launch_log),
                   live_error_count=report.error_count, live_first_error=first_error(report.launch_errors),
                   launch_missing=[m for m in shown.launch_missing if m.rsplit("/", 1)[-1] not in external_names],
                   live_not_seen=[n.name for n in shown.nodes if n.id not in matches],
                   live_not_built=sorted(set(shown.packages) - set(report.built)))


def _resolve_unknown(node: fp.ForeignNode, live_ports: list) -> List[fp.Endpoint]:
    """
    A port the code builds at runtime ('? load_map_service_name_') gets the real name the run showed, so the map
    has one port and not a red one beside a yellow one. Only when it is unambiguous:
    1. the last part of a live name is a whole part of an identifier in the code text (load_map in
       load_map_service_name_); the longest such name wins, and no live port may be claimed twice;
    2. otherwise, when exactly one port of that kind is still unknown and exactly one live port of that kind is
       still unexplained (ports ROS creates by itself do not count).
    If the code names that port elsewhere too, the unknown one is dropped. The code text stays in `original`.
    """
    endpoints = node.endpoints
    known = {(e.kind, node.key(e)) for e in endpoints if e.resolved}
    unknown = [i for i, e in enumerate(endpoints) if not e.resolved]
    claims = {}
    for i in unknown:
        parts = [f"_{word}_" for word in re.findall(r"\w+", endpoints[i].name)]
        scored = [(len(last), j) for j, (kind, name, _type) in enumerate(live_ports)
                  for last in (name.rsplit("/", 1)[-1],)
                  if kind == endpoints[i].kind and len(last) >= 3 and any(f"_{last}_" in part for part in parts)]
        best = max((score for score, _j in scored), default=0)
        top = [j for score, j in scored if score == best]
        if len(top) == 1:
            claims[i] = top[0]
    claimed = list(claims.values())
    pairs = {i: j for i, j in claims.items() if claimed.count(j) == 1}
    for kind in {endpoints[i].kind for i in unknown}:
        left = [i for i in unknown if i not in pairs and endpoints[i].kind == kind]
        free = [j for j, (port_kind, name, _type) in enumerate(live_ports)
                if port_kind == kind and j not in pairs.values() and (kind, name) not in known
                and not name.endswith(_AUTO_SUFFIXES)]
        if len(left) == 1 and len(free) == 1:
            pairs[left[0]] = free[0]
    resolved = []
    for i, endpoint in enumerate(endpoints):
        if i not in pairs:
            resolved.append(endpoint)
            continue
        kind, name, msg_type = live_ports[pairs[i]]
        if (kind, name) not in known:
            resolved.append(replace(endpoint, name=name, resolved=True, msg_type=endpoint.msg_type or msg_type,
                                    live=True, original=endpoint.name))
    return resolved


def missing_arguments(launch_log: List[str]) -> List[str]:
    return list(dict.fromkeys(name for line in launch_log for name in _MISSING_ARGUMENT.findall(line)))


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
