"""
Reading someone else's ROS 2 project without touching it: packages, nodes, topics, services, actions.

A static map, not rqt_graph: names built at runtime (parameters, variables, f-strings) cannot be known
here, so such an endpoint keeps its source text and has resolved=False instead of a guessed name.
Launch remappings and namespaces are not applied; files that use them are reported in warnings.

The scan only reads. Writing happens in two functions: make_copy (a new folder of Studio's own) and
write_source (called by the map window only after the user chose a copy or the original).
No Qt, no docker.
"""
import ast
import functools
import json
import os
import re
import shutil
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field, replace
from typing import Dict, List, Optional

from core import foreign_launch
from core.foreign_launch import join_namespace
from core.workspace_manager import WorkspaceManager

SKIP_DIRS = {".git", "build", "install", "log", "__pycache__", ".blueprint", "node_modules", ".vscode", ".idea"}
TEST_DIRS = {"test", "tests"}
IGNORE_MARKERS = {"COLCON_IGNORE", "AMENT_IGNORE"}
CPP_SOURCES = (".cpp", ".cc", ".cxx")
CPP_HEADERS = (".hpp", ".h", ".hh", ".hxx")
MAX_FILE_BYTES = 1_000_000
COPY_MARKER = ".studio_copy.json"

PUB, SUB, SERVICE, CLIENT, ACTION_SERVER, ACTION_CLIENT = (
    "pub", "sub", "service", "client", "action_server", "action_client")
OUTPUT_KINDS = (PUB, CLIENT, ACTION_CLIENT)      # same direction as the wires in Studio
LINK_PAIRS = {PUB: SUB, CLIENT: SERVICE, ACTION_CLIENT: ACTION_SERVER}
ROLE_NODE, ROLE_PLUGIN, ROLE_LAUNCHER, ROLE_HELPER = "node", "plugin", "launcher", "helper"
ROLE_LIVE = "live"        # seen running, no source found in this folder
LIVE_ID_PREFIX = "live:"
NODE_BASES = {"Node", "LifecycleNode"}


@dataclass
class Endpoint:
    kind: str
    name: str              # the resolved name, or the source text if resolved is False
    resolved: bool
    msg_type: str = ""
    line: int = 0
    original: str = ""     # the name in the code, if a launch file remapped it
    live: bool = False     # seen only on the running system, not in the code

    @property
    def port(self) -> str:
        prefix = {SERVICE: "srv ", CLIENT: "srv ", ACTION_SERVER: "act ", ACTION_CLIENT: "act "}.get(self.kind, "")
        return f"{prefix}{'' if self.resolved else '? '}{self.name}"


@dataclass
class ForeignNode:
    id: str                # path of the main file relative to the project root
    name: str
    package: str
    language: str
    file: str
    executable: str = ""
    ros_name: str = ""
    endpoints: List[Endpoint] = field(default_factory=list)
    role: str = ROLE_NODE  # plugin: loaded into another process; helper: code that uses a node made elsewhere
    namespace: str = ""    # from a launch file

    def full_name(self, name: str) -> str:
        """A ROS name as seen from this node: /absolute, relative to the namespace, ~/private."""
        if name.startswith("/"):
            return "/" + name.strip("/")
        if name.startswith("~/"):
            name = f"{self.ros_name or self.name}/{name[2:]}"
        return join_namespace(self.namespace, name)

    def key(self, endpoint: Endpoint) -> Optional[str]:
        """Name used to match endpoints between nodes; None if it is not known."""
        return self.full_name(endpoint.name) if endpoint.resolved else None


@dataclass
class Link:
    out_node: str
    out_port: str
    in_node: str
    in_port: str
    kind: str
    live: bool = False     # at least one end was seen only on the running system


@dataclass
class ForeignMap:
    root: str
    packages: Dict[str, str] = field(default_factory=dict)       # package name -> folder relative to root
    nodes: List[ForeignNode] = field(default_factory=list)
    links: List[Link] = field(default_factory=list)
    launch_files: List[str] = field(default_factory=list)
    remapping_files: List[str] = field(default_factory=list)     # launch files whose remaps the map ignores
    unreadable: List[str] = field(default_factory=list)          # could not be parsed or too big
    launchers: List[str] = field(default_factory=list)           # main() that only starts a node from elsewhere
    launches: Dict[str, foreign_launch.LaunchFile] = field(default_factory=dict)  # launch files that describe nodes
    launch_targets: Dict[tuple, str] = field(default_factory=dict)  # (package, executable or class) -> node id
    # filled by apply_launch only
    launch_file: str = ""
    launch_missing: List[str] = field(default_factory=list)      # started by it, but not found in this project
    launch_unknown: int = 0                                      # entries with names computed at launch time
    # filled by live_graph.merge_live only
    live_file: str = ""
    live_seen: int = 0
    live_new_links: int = 0
    live_not_seen: List[str] = field(default_factory=list)       # on the map, but not seen running
    live_external: List[str] = field(default_factory=list)       # seen running, no source in this folder
    live_deps_failed: bool = False                               # rosdep could not install everything
    live_fake_tf: bool = False                                   # the run used transforms Studio made up
    live_missing_args: List[str] = field(default_factory=list)   # the launch file refused to start without them
    live_error_count: int = 0                                    # ERROR and FATAL lines in the log of the run
    live_first_error: str = ""
    live_not_built: List[str] = field(default_factory=list)      # packages of this folder the build did not produce


# ---------- reading ----------

def read_source(path: str):
    """(text, encoding, uses_crlf): enough to write the file back the way it was."""
    with open(path, "rb") as f:
        raw = f.read()
    for enc in ("utf-8", "cp1251", "latin-1"):       # latin-1 decodes anything
        try:
            text = raw.decode(enc)
            break
        except UnicodeDecodeError:
            continue
    crlf = "\r\n" in text
    return text.replace("\r\n", "\n"), enc, crlf


def write_source(root: str, rel: str, text: str, encoding: str = "utf-8", crlf: bool = False) -> None:
    """Writes only inside root. Encoding errors raise before the file is touched."""
    target = os.path.realpath(os.path.join(root, rel))
    base = os.path.realpath(root)
    if not target.startswith(base.rstrip(os.sep) + os.sep):
        raise ValueError(f"{rel} is outside {root}")
    data = (text.replace("\n", "\r\n") if crlf else text).encode(encoding)
    tmp = target + ".studio_tmp"
    with open(tmp, "wb") as f:
        f.write(data)
    try:
        _replace_with_retry(tmp, target)
    except OSError:
        os.remove(tmp)      # the original is intact; leave no stray file in someone else's project
        raise


def _replace_with_retry(source: str, target: str, attempts: int = 10, delay: float = 0.05) -> None:
    """On Windows a QFileSystemWatcher on the folder briefly holds the target (about 1.5% of replaces fail)."""
    for attempt in range(attempts):
        try:
            os.replace(source, target)
            return
        except PermissionError:
            if attempt == attempts - 1:
                raise
            time.sleep(delay)


# ---------- Python ----------

_PY_CALLS = {
    "create_publisher": (PUB, 0, 1, "msg_type", "topic"),
    "create_lifecycle_publisher": (PUB, 0, 1, "msg_type", "topic"),
    "create_subscription": (SUB, 0, 1, "msg_type", "topic"),
    "create_service": (SERVICE, 0, 1, "srv_type", "srv_name"),
    "create_client": (CLIENT, 0, 1, "srv_type", "srv_name"),
    "ActionServer": (ACTION_SERVER, 1, 2, "action_type", "action_name"),
    "ActionClient": (ACTION_CLIENT, 1, 2, "action_type", "action_name"),
}


def _python_constants(tree) -> Dict[str, str]:
    """Names and self.attributes assigned one string in this file; assigned twice means unknown."""
    found: Dict[str, Optional[str]] = {}
    for n in ast.walk(tree):
        if isinstance(n, ast.Assign):
            targets, value = n.targets, n.value
        elif isinstance(n, ast.AnnAssign) and n.value is not None:
            targets, value = [n.target], n.value
        else:
            continue
        for target in targets:
            if isinstance(target, ast.Name):
                key = target.id
            elif (isinstance(target, ast.Attribute) and isinstance(target.value, ast.Name)
                  and target.value.id == "self"):
                key = "self." + target.attr
            else:
                continue
            string = value.value if isinstance(value, ast.Constant) and isinstance(value.value, str) else None
            found[key] = string if key not in found or found[key] == string else None
    return {k: v for k, v in found.items() if v is not None}


def _python_name(node, constants):
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value, True
    key = None
    if isinstance(node, ast.Name):
        key = node.id
    elif isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "self":
        key = "self." + node.attr
    if key in constants:
        return constants[key], True
    return ast.unparse(node), False


def scan_python(text: str):
    """(is_node, ros_name, endpoints). Raises SyntaxError for code that does not parse."""
    tree = ast.parse(text)
    constants = _python_constants(tree)
    endpoints, ros_name, is_node = [], "", False
    for n in ast.walk(tree):
        if isinstance(n, ast.ClassDef):
            for base in n.bases:
                base_name = base.attr if isinstance(base, ast.Attribute) else getattr(base, "id", "")
                if base_name in ("Node", "LifecycleNode"):
                    is_node = True
                    for call in ast.walk(n):
                        if (isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
                                and call.func.attr == "__init__" and call.args and not ros_name):
                            value, known = _python_name(call.args[0], constants)
                            ros_name = value if known else ""
        if not isinstance(n, ast.Call):
            continue
        func = n.func.attr if isinstance(n.func, ast.Attribute) else getattr(n.func, "id", "")
        if func == "create_node" and n.args:
            is_node = True
            value, known = _python_name(n.args[0], constants)
            ros_name = ros_name or (value if known else "")
        spec = _PY_CALLS.get(func)
        if not spec:
            continue
        kind, type_pos, name_pos, type_kw, name_kw = spec
        keywords = {k.arg: k.value for k in n.keywords}
        type_node = n.args[type_pos] if len(n.args) > type_pos else keywords.get(type_kw)
        name_node = n.args[name_pos] if len(n.args) > name_pos else keywords.get(name_kw)
        if name_node is None:
            continue
        name, resolved = _python_name(name_node, constants)
        endpoints.append(Endpoint(kind, name, resolved, ast.unparse(type_node) if type_node else "", n.lineno))
    return is_node or bool(endpoints), ros_name, endpoints


# ---------- C++ ----------

_CPP_CALL = re.compile(
    r"(?P<scope>\b\w+::)?\b(?P<func>create_publisher|create_subscription|create_service|create_client"
    r"|create_server|create_action_server|create_action_client)\s*(?=<)")
# create_action_* are methods of a project's own node class (Nav2), called with the name first
_CPP_KINDS = {"create_publisher": PUB, "create_subscription": SUB, "create_service": SERVICE,
              "create_client": CLIENT, "create_server": ACTION_SERVER,
              "create_action_server": ACTION_SERVER, "create_action_client": ACTION_CLIENT}
_CPP_NODE = re.compile(r"\brclcpp::Node\b|\brclcpp_lifecycle::LifecycleNode\b|\brclcpp::init\b")
_CPP_ROS_NAME = re.compile(
    r"(?:\b(?:rclcpp::)?Node|\b(?:rclcpp_lifecycle::)?LifecycleNode|Node::make_shared|make_shared<\s*rclcpp::Node\s*>)"
    r"\s*\(\s*\"(\w+)\"")
_CPP_LITERAL = re.compile(r'^(?:std::string\s*\(\s*)?"([^"]*)"\s*\)?\s*s?$')
_CPP_CONSTANT = re.compile(
    r'(?:^|[;{}\n])\s*(?:static\s+|inline\s+|const\s+|constexpr\s+)*(?:std::string(?:_view)?|char\s*(?:const\s*)?\*|'
    r'char|auto)\s+(?:const\s+)?(\w+)(?:\[\])?\s*=\s*"([^"]*)"\s*;')
_CPP_DEFINE = re.compile(r'^\s*#\s*define\s+(\w+)\s+"([^"]*)"', re.M)
# a project's own wrapper: make_unique<nav2_util::TwistPublisher>(node, "cmd_vel")
_CPP_WRAPPER = re.compile(r"\b(?:make_(?:unique|shared)\s*<\s*)?(?:\w+::)*\w*(Publisher|Subscriber)\s*>?\s*(?=\()")


@functools.lru_cache(maxsize=4)     # a file is asked several times in a row: ports, classes, role
def _strip_cpp_comments(text: str) -> str:
    """Comments become spaces, so strings stay intact and line numbers stay right."""
    out, i, n = [], 0, len(text)
    while i < n:
        c = text[i]
        two = text[i:i + 2]
        if c == '"':
            j = i + 1
            while j < n and text[j] != '"' and text[j] != "\n":
                j += 2 if text[j] == "\\" else 1
            out.append(text[i:j + 1])
            i = j + 1
        elif two == "//":
            j = text.find("\n", i)
            j = n if j < 0 else j
            out.append(" " * (j - i))
            i = j
        elif two == "/*":
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append("".join(ch if ch == "\n" else " " for ch in text[i:j]))
            i = j
        else:
            out.append(c)
            i += 1
    return "".join(out)


def _balanced(text: str, start: int, opening: str, closing: str):
    """(content, index after the closing bracket) or None. text[start] must be the opening bracket."""
    depth, i, in_string = 0, start, False
    while i < len(text):
        c = text[i]
        if in_string:
            if c == "\\":
                i += 1
            elif c == '"':
                in_string = False
        elif c == '"':
            in_string = True
        elif c == opening:
            depth += 1
        elif c == closing:
            depth -= 1
            if depth == 0:
                return text[start + 1:i], i + 1
        i += 1
    return None


def _split_args(text: str) -> List[str]:
    args, depth, current, in_string, i = [], 0, [], False, 0
    while i < len(text):
        c = text[i]
        if in_string:
            current.append(c)
            if c == "\\":
                i += 1
                current.append(text[i] if i < len(text) else "")
            elif c == '"':
                in_string = False
        elif c == '"':
            in_string = True
            current.append(c)
        elif c in "([{":                  # no < >: they also mean ->, << and comparisons
            depth += 1
            current.append(c)
        elif c in ")]}":
            depth -= 1
            current.append(c)
        elif c == "," and depth == 0:
            args.append("".join(current).strip())
            current = []
        else:
            current.append(c)
        i += 1
    if current:
        args.append("".join(current).strip())
    return args


def scan_cpp(text: str):
    """(is_node, ros_name, endpoints)."""
    code = _strip_cpp_comments(text)
    constants: Dict[str, Optional[str]] = {}
    for rx in (_CPP_CONSTANT, _CPP_DEFINE):
        for m in rx.finditer(code):
            constants[m.group(1)] = m.group(2) if constants.get(m.group(1), m.group(2)) == m.group(2) else None
    endpoints = []
    for m in _CPP_CALL.finditer(code):
        scope, func = m.group("scope") or "", m.group("func")
        action = scope == "rclcpp_action::"
        if func == "create_server" and not action:
            continue
        template = _balanced(code, m.end(), "<", ">")
        if not template:
            continue
        msg_type, after = template
        while after < len(code) and code[after].isspace():
            after += 1
        if after >= len(code) or code[after] != "(":
            continue
        call = _balanced(code, after, "(", ")")
        if not call:
            continue
        args = _split_args(call[0])
        position = 0
        if scope:
            # free functions take the node first, as one argument or as several interfaces
            literals = [i for i, a in enumerate(args) if _CPP_LITERAL.match(a) or constants.get(a) is not None]
            position = literals[0] if literals else 1
        if len(args) <= position:
            continue
        kind = ACTION_CLIENT if action and func == "create_client" else _CPP_KINDS[func]
        raw = args[position]
        literal = _CPP_LITERAL.match(raw)
        if literal:
            name, resolved = literal.group(1), True
        elif constants.get(raw) is not None:
            name, resolved = constants[raw], True
        else:
            name, resolved = " ".join(raw.split()), False
        endpoints.append(Endpoint(kind, name, resolved, msg_type.strip(), code.count("\n", 0, m.start()) + 1))
    for m in _CPP_WRAPPER.finditer(code):
        call = _balanced(code, m.end(), "(", ")")
        args = _split_args(call[0]) if call else []
        # only (node, "name"): a single literal may be a node name, a variable may be anything
        literal = _CPP_LITERAL.match(args[1]) if len(args) >= 2 and not _CPP_LITERAL.match(args[0]) else None
        if literal and literal.group(1):
            kind = PUB if m.group(1) == "Publisher" else SUB
            endpoints.append(Endpoint(kind, literal.group(1), True, "", code.count("\n", 0, m.start()) + 1))
    ros_name = _CPP_ROS_NAME.search(code)
    is_node = bool(endpoints) or bool(_CPP_NODE.search(code))
    return is_node, ros_name.group(1) if ros_name else "", endpoints


_CPP_PLUGIN = re.compile(r"\b(?:PLUGINLIB_EXPORT_CLASS|BT_REGISTER_NODES)\s*\(")
_CPP_MAIN = re.compile(r"\bint\s+main\s*\(")
_CPP_COMPONENT = re.compile(r"\bRCLCPP_COMPONENTS_REGISTER_NODE\s*\(")
_CPP_CLASS = re.compile(r"\b(?:class|struct)\s+(?:\w+\s+)*?(\w+)\s*(?:final\s*)?:(?!:)\s*([^{;]+)\{")
_CPP_STARTED = re.compile(r"\bmake_(?:shared|unique)\s*<\s*([\w:]+)\s*>")
_PY_NODE = re.compile(r"^\s*class\s+\w+\s*\([^)]*\b(?:Node|LifecycleNode)\b|\bcreate_node\s*\(", re.M)


def cpp_classes(text: str) -> Dict[str, List[str]]:
    """{class: short names of its bases}: 'public nav2::LifecycleNode' gives LifecycleNode."""
    found: Dict[str, List[str]] = {}
    for name, bases in _CPP_CLASS.findall(_strip_cpp_comments(text)):
        shorts = (re.findall(r"(\w+)\s*(?:<.*)?$", base.strip()) for base in bases.split(","))
        found.setdefault(name, []).extend(short[0] for short in shorts if short)
    return found


def _has_node_class(classes: Dict[str, List[str]]) -> bool:
    return any(NODE_BASES.intersection(bases) for bases in classes.values())


def cpp_role(text: str, ros_name: str, endpoints: list, has_node_class: Optional[bool] = None) -> Optional[str]:
    """
    What the code declares; None if the file is not ROS code worth a place on the map.
    has_node_class comes from the whole project: the class is often declared in a header.
    """
    code = _strip_cpp_comments(text)
    if _CPP_PLUGIN.search(code):
        return ROLE_PLUGIN
    if has_node_class is None:
        has_node_class = _has_node_class(cpp_classes(text))
    if has_node_class or _CPP_COMPONENT.search(code):
        return ROLE_NODE
    if _CPP_MAIN.search(code):
        return ROLE_NODE if endpoints or ros_name else ROLE_LAUNCHER
    if ros_name:
        return ROLE_NODE
    return ROLE_HELPER if endpoints else None


# ---------- build files ----------

_CMAKE_ADD = re.compile(r"\badd_(executable|library)\s*\(\s*([^\s)]+)([^)]*)\)", re.I)
_CMAKE_COMPONENT = re.compile(r"\brclcpp_components_register_node\s*\(\s*([^\s)]+)[^)]*?\bEXECUTABLE\s+([^\s)]+)", re.I)
_CMAKE_PLUGIN = re.compile(r'\brclcpp_components_register_node\s*\([^)]*?\bPLUGIN\s+"([\w:]+)"[^)]*?\bEXECUTABLE\s+([^\s)]+)', re.I)
_SETUP_SCRIPT = re.compile(r"""['"]\s*([\w.-]+)\s*=\s*([\w.]+)\s*:\s*\w+\s*['"]""")


def _cmake_text(package_dir: str) -> str:
    """CMakeLists.txt without comments and with simple variables filled in, or an empty string."""
    path = os.path.join(package_dir, "CMakeLists.txt")
    if not os.path.isfile(path):
        return ""
    text = re.sub(r"#[^\n]*", "", read_source(path)[0])
    # set(executable_name controller_server), then add_executable(${executable_name} src/main.cpp)
    variables = dict(re.findall(r"\bset\s*\(\s*(\w+)\s+([\w.-]+)\s*\)", text, re.I))
    return re.sub(r"\$\{(\w+)\}", lambda m: variables.get(m.group(1), m.group(0)), text)


def _cmake_components(package_dir: str) -> List[tuple]:
    """(executable, short class name) of rclcpp_components_register_node(... PLUGIN "a::B" EXECUTABLE c)."""
    return [(executable, plugin.split("::")[-1])
            for plugin, executable in _CMAKE_PLUGIN.findall(_cmake_text(package_dir)) if "$" not in executable]


def _cmake_executables(package_dir: str) -> Dict[str, str]:
    """Source path relative to the package -> executable name. Only literal names."""
    text = _cmake_text(package_dir)
    by_target: Dict[str, List[str]] = {}
    out: Dict[str, str] = {}
    for kind, target, rest in _CMAKE_ADD.findall(text):
        sources = [s for s in rest.split() if s.lower().endswith(CPP_SOURCES) and "$" not in s]
        by_target[target] = sources
        if kind.lower() == "executable" and "$" not in target:
            for source in sources:
                out[os.path.normpath(source)] = target
    for library, executable in _CMAKE_COMPONENT.findall(text):
        sources = by_target.get(library, [])
        # one library often registers many nodes: then it is unknown which source is which
        if "$" not in executable and len(sources) == 1:
            out[os.path.normpath(sources[0])] = executable
    return out


def _python_executables(package_dir: str) -> Dict[str, str]:
    """Module path relative to the package ('pkg/talker.py') -> console script name."""
    path = os.path.join(package_dir, "setup.py")
    if not os.path.isfile(path):
        return {}
    return {os.path.normpath(module.replace(".", "/") + ".py"): script
            for script, module in _SETUP_SCRIPT.findall(read_source(path)[0])}


def _package_name(path: str) -> str:
    try:
        el = ET.parse(path).getroot().find("name")
        return (el.text or "").strip() if el is not None else ""
    except (ET.ParseError, OSError):
        return ""


# ---------- the scan ----------

def _walk(root: str):
    for folder, dirs, files in os.walk(root):
        if IGNORE_MARKERS & set(files):
            dirs[:] = []
            continue
        dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS and not d.startswith("."))
        yield folder, dirs, sorted(files)


_TEST_WORD = re.compile(r"(?:^|[_.-])(?:tests?|testing)(?:$|[_.-])", re.I)


def is_test_node(node: ForeignNode) -> bool:
    """A rough guess from names: nav2_system_tests, foo_test.cpp, test_bar.py. Not contest, not latest."""
    parts = [node.package or ""] + node.file.replace("\\", "/").split("/")
    return any(_TEST_WORD.search(part) for part in parts)


def _keeping(result: ForeignMap, kept: List[ForeignNode]) -> ForeignMap:
    ids = {n.id for n in kept}
    return replace(result, nodes=kept, links=[l for l in result.links if l.out_node in ids and l.in_node in ids])


def without_tests(result: ForeignMap) -> ForeignMap:
    """The same map without test nodes and their wires."""
    return _keeping(result, [n for n in result.nodes if not is_test_node(n)])


def only_processes(result: ForeignMap) -> ForeignMap:
    """The same map without plugins and helper code, and without their wires."""
    return _keeping(result, [n for n in result.nodes if n.role in (ROLE_NODE, ROLE_LIVE)])


LIFECYCLE_SERVICES = ("change_state", "get_state", "get_available_states", "get_available_transitions",
                      "get_transition_graph")


def is_lifecycle_management(kind: str, name: str) -> bool:
    """A lifecycle manager asking or switching a node's state: real, but on a big map it hides the design."""
    return kind in (SERVICE, CLIENT) and name.rsplit("/", 1)[-1] in LIFECYCLE_SERVICES


def without_lifecycle_management(result: ForeignMap) -> ForeignMap:
    """The same map without the ports and wires that manage lifecycle states."""
    nodes = [replace(n, endpoints=[e for e in n.endpoints if not is_lifecycle_management(e.kind, e.name)])
             for n in result.nodes]
    ports = {(n.id, e.port) for n in nodes for e in n.endpoints}
    return replace(result, nodes=nodes, links=[l for l in result.links
                                               if (l.out_node, l.out_port) in ports and (l.in_node, l.in_port) in ports])


def only_linked(result: ForeignMap) -> ForeignMap:
    """The same map without nodes that have no wire to another node. A wire to itself does not count."""
    links = [l for l in result.links if l.out_node != l.in_node]
    ids = {x for l in links for x in (l.out_node, l.in_node)}
    return replace(result, nodes=[n for n in result.nodes if n.id in ids], links=links)


def scan_project(root: str) -> ForeignMap:
    root = os.path.abspath(root)
    result = ForeignMap(root=root)

    package_dirs: Dict[str, str] = {}
    for folder, _, files in _walk(root):
        if "package.xml" in files:
            name = _package_name(os.path.join(folder, "package.xml")) or os.path.basename(folder)
            package_dirs[folder] = name
            result.packages[name] = os.path.relpath(folder, root).replace(os.sep, "/")

    def owner(folder):
        while True:
            if folder in package_dirs:
                return folder
            parent = os.path.dirname(folder)
            if parent == folder or not folder.startswith(root) or folder == root:
                return None
            folder = parent

    executables: Dict[str, str] = {}
    for package_dir in package_dirs:
        for source, name in {**_cmake_executables(package_dir), **_python_executables(package_dir)}.items():
            executables[os.path.normpath(os.path.join(package_dir, source))] = name

    # first pass: read everything, because a .cpp is judged by the class declared in its header
    sources = []
    classes_by_stem: Dict[tuple, Dict[str, List[str]]] = {}
    for folder, dirs, files in _walk(root):
        dirs[:] = [d for d in dirs if d not in TEST_DIRS]
        for name in files:
            full = os.path.join(folder, name)
            rel = os.path.relpath(full, root).replace(os.sep, "/")
            lower = name.lower()
            if lower.endswith((".launch.py", ".launch.xml", ".launch.yaml", ".launch")) or (
                    os.path.basename(folder) == "launch" and lower.endswith((".py", ".xml", ".yaml"))):
                result.launch_files.append(rel)
                _check_remaps(full, rel, result)
                try:
                    described = foreign_launch.parse(rel, read_source(full)[0])
                except OSError:
                    continue
                if described.entries or described.includes:
                    result.launches[rel] = described
                continue
            is_python = lower.endswith(".py") and name not in ("setup.py", "__init__.py", "conf.py")
            is_source = lower.endswith(CPP_SOURCES)
            is_header = lower.endswith(CPP_HEADERS)
            if not (is_python or is_source or is_header):
                continue
            try:
                if os.path.getsize(full) > MAX_FILE_BYTES:
                    result.unreadable.append(rel)
                    continue
                text = read_source(full)[0]
                is_node, ros_name, endpoints = scan_python(text) if is_python else scan_cpp(text)
            except (OSError, SyntaxError, ValueError):
                result.unreadable.append(rel)
                continue
            package_dir = owner(folder)
            package = package_dirs.get(package_dir, "")
            stem_key = (package, os.path.splitext(name)[0])
            if not is_python:
                stem_classes = classes_by_stem.setdefault(stem_key, {})
                for class_name, bases in cpp_classes(text).items():
                    stem_classes.setdefault(class_name, []).extend(bases)
            sources.append((rel, full, text, package, stem_key, is_python, is_header, is_node, ros_name, endpoints))

    # a class others derive from is a base (nav2::LifecycleNode), not a process
    derived_from = {base for classes in classes_by_stem.values() for bases in classes.values() for base in bases}
    process_stems = {stem for stem, classes in classes_by_stem.items()
                     if _has_node_class({c: b for c, b in classes.items() if c not in derived_from})}

    by_stem: Dict[tuple, ForeignNode] = {}
    headers = []
    plugin_stems = set()       # the export macro may sit in a .cpp without ports, the ports in its header
    started = []               # launchers: (package, executable, classes they start)
    for rel, full, text, package, stem_key, is_python, is_header, is_node, ros_name, endpoints in sources:
        if is_python:
            role = ROLE_NODE if _PY_NODE.search(text) else ROLE_HELPER
        else:
            role = cpp_role(text, ros_name, endpoints, stem_key in process_stems)
        if role == ROLE_PLUGIN:
            plugin_stems.add(stem_key)
        if is_header:
            if endpoints:
                headers.append((stem_key, rel, package, ros_name, endpoints))
            continue
        if not is_python and role == ROLE_LAUNCHER and is_node:
            result.launchers.append(rel)
            executable = executables.get(os.path.normpath(full))
            if executable:
                classes = [c.split("::")[-1] for c in _CPP_STARTED.findall(_strip_cpp_comments(text))
                           if not c.startswith("rclcpp::")]
                started.append((package, executable, classes))
            continue
        # a .cpp of a node class counts even without ports of its own: they may hide behind project wrappers
        if role is None or not (is_node or stem_key in process_stems):
            continue
        executable = executables.get(os.path.normpath(full), "")
        label = ros_name or executable or stem_key[1]
        node = ForeignNode(rel, label, package, "python" if is_python else "cpp", rel,
                           executable, ros_name, endpoints, role)
        result.nodes.append(node)
        by_stem.setdefault(stem_key, node)

    for stem_key, rel, package, ros_name, endpoints in headers:      # a class declared in foo.hpp, foo.cpp
        node = by_stem.get(stem_key)
        if node is not None:
            node.endpoints += endpoints
            node.ros_name = node.ros_name or ros_name
            if stem_key in plugin_stems:
                node.role = ROLE_PLUGIN
        else:
            role = (ROLE_PLUGIN if stem_key in plugin_stems else
                    ROLE_NODE if stem_key in process_stems else ROLE_HELPER)
            node = ForeignNode(rel, ros_name or stem_key[1], package, "cpp", rel, "", ros_name, endpoints, role)
            result.nodes.append(node)
            by_stem[stem_key] = node

    # what a launch file names: an executable (often a launcher of a class declared elsewhere) or a class
    targets = result.launch_targets
    for node in result.nodes:
        if node.executable:
            targets[(node.package, node.executable)] = node.id
    for stem_key, classes in classes_by_stem.items():
        node = by_stem.get(stem_key)
        if node is not None:
            for class_name in classes:
                targets.setdefault((node.package, class_name), node.id)
    by_id = {node.id: node for node in result.nodes}
    for package_dir, package in package_dirs.items():
        started += [(package, executable, [class_name]) for executable, class_name in _cmake_components(package_dir)]
    for package, executable, classes in started:
        node_id = next((targets[(package, c)] for c in classes if (package, c) in targets), None)
        if node_id is not None:
            targets.setdefault((package, executable), node_id)
            by_id[node_id].executable = by_id[node_id].executable or executable

    for node in result.nodes:
        unique, seen = [], set()
        for endpoint in node.endpoints:
            if (endpoint.kind, endpoint.name) not in seen:
                seen.add((endpoint.kind, endpoint.name))
                unique.append(endpoint)
        node.endpoints = unique
    result.links = find_links(result.nodes)
    return result


def _check_remaps(full: str, rel: str, result: ForeignMap) -> None:
    try:
        text = read_source(full)[0]
    except OSError:
        return
    if "remappings" in text or "<remap" in text or "remap:" in text:
        result.remapping_files.append(rel)


def find_links(nodes: List[ForeignNode]) -> List[Link]:
    """Wires between endpoints with the same resolved name. Unresolved ones are never guessed."""
    inputs: Dict[tuple, list] = {}
    for node in nodes:
        for endpoint in node.endpoints:
            if endpoint.kind not in OUTPUT_KINDS and node.key(endpoint):
                inputs.setdefault((endpoint.kind, node.key(endpoint)), []).append((node, endpoint))
    links = []
    for node in nodes:
        for endpoint in node.endpoints:
            if endpoint.kind in OUTPUT_KINDS and node.key(endpoint):
                for other, target in inputs.get((LINK_PAIRS[endpoint.kind], node.key(endpoint)), []):
                    links.append(Link(node.id, endpoint.port, other.id, target.port, endpoint.kind,
                                      endpoint.live or target.live))
    return links


# ---------- applying a launch file ----------

def _launch_entries(result: ForeignMap, rel: str, namespace="", remaps=(), seen=()):
    """Entries of a file and of what it includes, with the scope of the include applied."""
    described = result.launches.get(rel)
    if described is None or rel in seen:
        return [], []
    seen = (*seen, rel)
    entries, missing = [], []
    for entry in described.entries:
        entries.append(replace(entry, namespace=join_namespace(namespace, entry.namespace),
                               remaps=[*remaps, *entry.remaps]))
    folder = rel.rsplit("/", 1)[0] if "/" in rel else ""
    for include in described.includes:
        candidates = [f for f in result.launch_files if f.rsplit("/", 1)[-1] == include.file]
        # the package of an include is often a substitution: the same folder first, then a single match
        target = next((f for f in candidates if f == f"{folder}/{include.file}"),
                      candidates[0] if len(candidates) == 1 else None)
        if target is None:
            missing.append(include.file)
            continue
        inner, inner_missing = _launch_entries(result, target, join_namespace(namespace, include.namespace),
                                               [*remaps, *include.remaps], seen)
        entries += inner
        missing += inner_missing
    return entries, missing


def _launch_target(result: ForeignMap, entry) -> Optional[str]:
    if entry.plugin:
        return result.launch_targets.get((entry.package, entry.plugin.split("::")[-1]))
    found = result.launch_targets.get((entry.package, entry.executable))
    if found:
        return found
    # no build file says which source it is: only an exact and unique match in the package, by file then by name
    package_nodes = [n for n in result.nodes if n.package == entry.package]
    by_file = [n.id for n in package_nodes if os.path.splitext(os.path.basename(n.file))[0] == entry.executable]
    by_name = [n.id for n in package_nodes if entry.executable in (n.ros_name, n.name)]
    return next((found[0] for found in (by_file, by_name) if len(found) == 1), None)


def apply_launch(result: ForeignMap, rel: str) -> ForeignMap:
    """
    The map of what this launch file starts: only those nodes, with its names, namespaces and remaps.
    A node started twice (for example with and without composition) keeps the first description.
    """
    entries, missing = _launch_entries(result, rel)
    by_id = {n.id: n for n in result.nodes}
    nodes: Dict[str, ForeignNode] = {}
    unknown = 0
    for entry in entries:
        node_id = _launch_target(result, entry)
        if node_id is None:
            label = entry.plugin or entry.executable or entry.name
            missing.append(f"{entry.package}/{label}")
            continue
        if node_id in nodes:
            continue
        unknown += not entry.known
        base = by_id[node_id]
        node = replace(base, name=entry.name or base.name, ros_name=entry.name or base.ros_name,
                       namespace=entry.namespace, endpoints=[])
        rules = {node.full_name(source): target for source, target in entry.remaps}
        for endpoint in base.endpoints:
            target = rules.get(node.full_name(endpoint.name)) if endpoint.resolved else None
            node.endpoints.append(replace(endpoint, name=target, original=endpoint.name) if target else endpoint)
        nodes[node_id] = node
    shown = list(nodes.values())
    return replace(result, nodes=shown, links=find_links(shown), launch_file=rel,
                   launch_missing=list(dict.fromkeys(missing)), launch_unknown=unknown)


# ---------- the copy and the original ----------

def copies_root() -> str:
    """Next to the projects folder: everything inside that folder is listed as a Studio project."""
    return os.path.join(os.path.dirname(WorkspaceManager.WORKSPACE_DIR), "BlueprintStudioCopies")


def has_git(path: str) -> bool:
    """The folder or one of its parents is a git working tree."""
    path = os.path.abspath(path)
    while True:
        if os.path.exists(os.path.join(path, ".git")):
            return True
        parent = os.path.dirname(path)
        if parent == path:
            return False
        path = parent


def copy_origin(path: str) -> Optional[str]:
    """The original folder if this folder is a copy Studio made, otherwise None."""
    try:
        with open(os.path.join(path, COPY_MARKER), encoding="utf-8") as f:
            return json.load(f).get("origin")
    except (OSError, ValueError, AttributeError):
        return None


def find_copy(origin: str) -> Optional[str]:
    """An existing copy of this project: reopening must not lose earlier edits."""
    base = copies_root()
    if not os.path.isdir(base):
        return None
    wanted = os.path.normcase(os.path.abspath(origin))
    for name in sorted(os.listdir(base)):
        candidate = os.path.join(base, name)
        found = copy_origin(candidate)
        if found and os.path.normcase(os.path.abspath(found)) == wanted:
            return candidate
    return None


def make_copy(origin: str) -> str:
    """Copies the project to Studio's own folder (no .git, no build output) and returns the new path."""
    origin = os.path.abspath(origin)
    base = copies_root()
    if os.path.normcase(os.path.abspath(base)).startswith(os.path.normcase(origin) + os.sep):
        raise ValueError(f"{base} is inside {origin}")
    os.makedirs(base, exist_ok=True)
    name = os.path.basename(origin.rstrip("/\\")) or "project"
    target, n = os.path.join(base, name), 1
    while os.path.exists(target):
        n += 1
        target = os.path.join(base, f"{name}_{n}")
    partial = target + ".partial"
    shutil.rmtree(partial, ignore_errors=True)
    shutil.copytree(origin, partial, symlinks=True, ignore=shutil.ignore_patterns(*SKIP_DIRS))
    with open(os.path.join(partial, COPY_MARKER), "w", encoding="utf-8") as f:
        json.dump({"origin": origin}, f, ensure_ascii=False)
    os.replace(partial, target)
    return target
