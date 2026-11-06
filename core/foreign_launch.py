"""
Reads ROS 2 launch files (Python, XML, YAML) without running them.

What is written literally is taken; anything computed at launch time is reported as unknown and never
guessed. Conditions are not evaluated, so every node described in the file counts. Pure logic: no Qt.
"""
import ast
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

_NODE_CALLS = {"Node", "LifecycleNode", "ComposableNode"}
_PUSH_CALLS = {"PushRosNamespace", "PushROSNamespace"}
_LAUNCH_FILE = re.compile(r"(?:[\w.-]*launch[\w.-]*\.(?:py|xml|ya?ml)|[\w.-]+\.launch)$")


@dataclass
class LaunchEntry:
    package: str
    executable: str = ""
    plugin: str = ""             # ComposableNode: the class instead of an executable
    name: str = ""
    namespace: str = ""
    remaps: List[Tuple[str, str]] = field(default_factory=list)
    known: bool = True           # False: some remap or namespace is computed at launch time
    line: int = 0


@dataclass
class LaunchInclude:
    file: str                    # base name: the package is often a substitution
    namespace: str = ""
    remaps: List[Tuple[str, str]] = field(default_factory=list)


@dataclass
class LaunchFile:
    entries: List[LaunchEntry] = field(default_factory=list)
    includes: List[LaunchInclude] = field(default_factory=list)


def join_namespace(outer: str, inner: str) -> str:
    if inner.startswith("/"):
        return inner.rstrip("/")
    parts = [p.strip("/") for p in (outer, inner) if p.strip("/")]
    return "/" + "/".join(parts) if parts else ""


# ---------- Python ----------

def _func_name(call: ast.Call) -> str:
    return call.func.attr if isinstance(call.func, ast.Attribute) else getattr(call.func, "id", "")


class _PythonLaunch:
    def __init__(self, tree):
        self.result = LaunchFile()
        self.values: Dict[str, Optional[ast.AST]] = {}     # a name assigned twice is unknown
        self.defaults: Dict[str, str] = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
                key = node.targets[0].id
                self.values[key] = None if key in self.values else node.value
            elif isinstance(node, ast.Call) and _func_name(node) == "DeclareLaunchArgument" and node.args:
                name = self.string(node.args[0])
                default = next((k.value for k in node.keywords if k.arg == "default_value"), None)
                if name and default is not None and self.string(default) is not None:
                    self.defaults[name] = self.string(default)
        self.visit(tree, "", [])

    def string(self, node, depth=0) -> Optional[str]:
        """The value if it is known without running anything. None otherwise."""
        if depth > 10:
            return None
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            return node.value
        if isinstance(node, ast.Name):
            value = self.values.get(node.id)
            return self.string(value, depth + 1) if value is not None else None
        if isinstance(node, ast.Call) and _func_name(node) == "LaunchConfiguration" and node.args:
            name = self.string(node.args[0], depth + 1)
            if name in self.defaults:
                return self.defaults[name]
            default = next((k.value for k in node.keywords if k.arg == "default"), None)
            return self.string(default, depth + 1) if default is not None else None
        return None

    def remaps(self, node, depth=0) -> Tuple[List[Tuple[str, str]], bool]:
        if depth > 10:
            return [], False
        if isinstance(node, ast.Name):
            value = self.values.get(node.id)
            return self.remaps(value, depth + 1) if value is not None else ([], False)
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
            left, left_known = self.remaps(node.left, depth + 1)
            right, right_known = self.remaps(node.right, depth + 1)
            return left + right, left_known and right_known
        if isinstance(node, (ast.List, ast.Tuple)):
            found, known = [], True
            for item in node.elts:
                pair = [self.string(x) for x in item.elts] if isinstance(item, (ast.List, ast.Tuple)) else []
                if len(pair) == 2 and None not in pair:
                    found.append((pair[0], pair[1]))
                else:
                    known = False
            return found, known
        return [], False

    def _group_scope(self, call, namespace, remaps):
        actions = next((k.value for k in call.keywords if k.arg == "actions"), call.args[0] if call.args else None)
        if not isinstance(actions, (ast.List, ast.Tuple)):
            return namespace, remaps, True
        known = True
        for action in actions.elts:
            if not isinstance(action, ast.Call):
                continue
            name = _func_name(action)
            keywords = {k.arg: k.value for k in action.keywords}
            if name in _PUSH_CALLS:
                value = keywords.get("namespace", action.args[0] if action.args else None)
                text = self.string(value) if value is not None else None
                known = known and text is not None
                namespace = join_namespace(namespace, text or "")
            elif name == "SetRemap":
                source = keywords.get("src", action.args[0] if action.args else None)
                target = keywords.get("dst", action.args[1] if len(action.args) > 1 else None)
                pair = (self.string(source) if source is not None else None,
                        self.string(target) if target is not None else None)
                if None in pair:
                    known = False
                else:
                    remaps = remaps + [pair]
        return namespace, remaps, known

    def _entry(self, call, namespace, remaps, scope_known):
        keywords = {k.arg: k.value for k in call.keywords if k.arg}
        package = self.string(keywords["package"]) if "package" in keywords else None
        if not package:
            return
        own_remaps, known = self.remaps(keywords["remappings"]) if "remappings" in keywords else ([], True)
        own_namespace = ""
        if "namespace" in keywords:
            text = self.string(keywords["namespace"])
            known = known and text is not None
            own_namespace = text or ""
        text_of = lambda key: (self.string(keywords[key]) or "") if key in keywords else ""
        self.result.entries.append(LaunchEntry(
            package, text_of("executable"), text_of("plugin"), text_of("name"),
            join_namespace(namespace, own_namespace), remaps + own_remaps, known and scope_known, call.lineno))

    def visit(self, node, namespace, remaps, scope_known=True):
        if isinstance(node, ast.Call):
            name = _func_name(node)
            if name == "GroupAction":
                namespace, remaps, known = self._group_scope(node, namespace, remaps)
                scope_known = scope_known and known
            elif name in _NODE_CALLS:
                self._entry(node, namespace, remaps, scope_known)
            elif name == "IncludeLaunchDescription":
                for item in ast.walk(node):
                    if isinstance(item, ast.Constant) and isinstance(item.value, str):
                        base = item.value.replace("\\", "/").rsplit("/", 1)[-1]
                        if _LAUNCH_FILE.search(base):
                            self.result.includes.append(LaunchInclude(base, namespace, list(remaps)))
                            break
                return
        for child in ast.iter_child_nodes(node):
            self.visit(child, namespace, remaps, scope_known)


# ---------- XML and YAML ----------

_SUBSTITUTION = re.compile(r"\$\(\s*var\s+([\w-]+)\s*\)")


def _plain(text: Optional[str], args: Dict[str, str]) -> Optional[str]:
    """XML and YAML values: $(var x) with a known default; any other substitution is unknown."""
    if text is None:
        return ""
    text = _SUBSTITUTION.sub(lambda m: args.get(m.group(1), m.group(0)), str(text))
    return None if "$(" in text else text


def _xml_include(path: Optional[str]) -> Optional[str]:
    base = (path or "").replace("\\", "/").rsplit("/", 1)[-1]
    return base if _LAUNCH_FILE.search(base) else None


def _visit_xml(element, namespace, remaps, args, result):
    for child in element:
        if child.tag == "arg" and child.get("name") and child.get("default") is not None:
            args[child.get("name")] = child.get("default")
    for child in element:
        if child.tag == "push-ros-namespace" or child.tag == "push_ros_namespace":
            namespace = join_namespace(namespace, _plain(child.get("namespace"), args) or "")
        elif child.tag == "set_remap":
            remaps = remaps + [(child.get("from", ""), child.get("to", ""))]
    for child in element:
        if child.tag == "group":
            _visit_xml(child, namespace, list(remaps), dict(args), result)
        elif child.tag == "include":
            base = _xml_include(child.get("file"))
            if base:
                result.includes.append(LaunchInclude(base, namespace, list(remaps)))
        elif child.tag in ("node", "composable_node") and child.get("pkg"):
            own_namespace = _plain(child.get("namespace"), args)
            pairs = [(r.get("from", ""), r.get("to", "")) for r in child.findall("remap")]
            texts = [_plain(x, args) for pair in pairs for x in pair]
            known = own_namespace is not None and None not in texts
            pairs = [(_plain(a, args), _plain(b, args)) for a, b in pairs]
            result.entries.append(LaunchEntry(
                child.get("pkg"), child.get("exec", ""), child.get("plugin", ""),
                _plain(child.get("name"), args) or "", join_namespace(namespace, own_namespace or ""),
                remaps + [p for p in pairs if None not in p], known))
        elif len(child):
            _visit_xml(child, namespace, remaps, args, result)


def _visit_yaml(items, namespace, remaps, args, result):
    for item in items if isinstance(items, list) else []:
        if not isinstance(item, dict):
            continue
        if isinstance(item.get("arg"), dict) and item["arg"].get("name"):
            if item["arg"].get("default") is not None:
                args[item["arg"]["name"]] = str(item["arg"]["default"])
        if isinstance(item.get("include"), dict):
            base = _xml_include(item["include"].get("file"))
            if base:
                result.includes.append(LaunchInclude(base, namespace, list(remaps)))
        node = item.get("node")
        if isinstance(node, dict) and node.get("pkg"):
            own_namespace = _plain(node.get("namespace"), args)
            pairs = [(_plain(r.get("from"), args), _plain(r.get("to"), args))
                     for r in node.get("remap") or [] if isinstance(r, dict)]
            known = own_namespace is not None and not any(None in p for p in pairs)
            result.entries.append(LaunchEntry(
                str(node["pkg"]), str(node.get("exec", "")), "", _plain(node.get("name"), args) or "",
                join_namespace(namespace, own_namespace or ""),
                remaps + [p for p in pairs if None not in p], known))


# ---------- entry point ----------

def parse(rel: str, text: str) -> LaunchFile:
    """Never raises on broken input: such a file simply describes nothing."""
    lower = rel.lower()
    try:
        if lower.endswith(".py"):
            return _PythonLaunch(ast.parse(text)).result
        if lower.endswith((".xml", ".launch")):
            root = ET.fromstring(text)
            result = LaunchFile()
            if root.tag == "launch":
                _visit_xml(root, "", [], {}, result)
            return result
        if lower.endswith((".yaml", ".yml")):
            import yaml
            data = yaml.safe_load(text)
            result = LaunchFile()
            if isinstance(data, dict) and "launch" in data:
                _visit_yaml(data["launch"], "", [], {}, result)
            return result
    except (SyntaxError, ValueError, ET.ParseError, RecursionError):
        return LaunchFile()
    except Exception as e:  # yaml.YAMLError without importing yaml at module level
        if type(e).__module__.startswith("yaml"):
            return LaunchFile()
        raise
    return LaunchFile()
