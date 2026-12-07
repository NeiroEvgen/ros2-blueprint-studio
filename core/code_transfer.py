"""
Moving the code of one node from someone else's ROS 2 project into a Studio project.

  plan_transfer()   what the node needs: its own files from its own package (by #include / import,
                    transitively), what it depends on and under which license. Nothing is written.
  apply_transfer()  copies those files to src/foreign/<package>/ of the Studio project, keeping the
                    paths they had in the package, and marks them for the build: the folder yellow,
                    the file with main() green (a node on the canvas).

Studio does not rewrite the foreign CMakeLists.txt or launch files: its own generator builds the copy
from the includes. Packages the node depends on are declared, not copied: their names come from the
package.xml of the original and are kept in .blueprint/transfers.json, from where the generator puts
them into find_package and <depend> (rosdep installs them).

The license of the package goes with the code: LICENSE (and NOTICE) are copied next to it and the
license is written into the generated package.xml. Studio shows the license and warns; it does not
judge whether copying is allowed.

The original is only read. No Qt, no docker.
"""
import json
import os
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from core import build_marks, generated_files, import_closure
from core import foreign_project as fp
from core.layout import ProjectLayout

FOREIGN_DIR = "foreign"                      # under src/ of the Studio project
RECORDS_FILE = "transfers.json"              # under .blueprint/
MAX_FILES = 400                              # a node that needs more is not "one node"

PERMISSIVE, WEAK_COPYLEFT, COPYLEFT, PROPRIETARY, UNKNOWN = (
    "permissive", "weak_copyleft", "copyleft", "proprietary", "unknown")
OK, WARN, DANGER = "ok", "warn", "danger"

# problems of a license, worst first
NO_LICENSE = "none"                          # no tag, no file: by default nobody may copy it
LICENSE_MISMATCH = "mismatch"                # package.xml says one thing, the LICENSE file another
LICENSE_COPYLEFT = "copyleft"                # GPL / AGPL: the terms reach the project it is copied into
LICENSE_PROPRIETARY = "proprietary"
LICENSE_WEAK = "weak_copyleft"               # LGPL / MPL: changes to these files stay under it
LICENSE_UNRECOGNIZED = "unrecognized"        # a file or a tag Studio cannot read
DANGER_PROBLEMS = (NO_LICENSE, LICENSE_MISMATCH, LICENSE_COPYLEFT, LICENSE_PROPRIETARY)

_LICENSE_FILES = ("LICENSE", "LICENSE.txt", "LICENSE.md", "LICENSE.rst", "LICENCE", "LICENCE.txt",
                  "COPYING", "COPYING.txt", "COPYING.LESSER", "COPYRIGHT")
_NOTICE_FILES = ("NOTICE", "NOTICE.txt", "NOTICE.md")
_LICENSE_BYTES = 8000

# a tag in package.xml: short names, in this order (LGPL contains GPL)
_TAG_RULES = (
    (re.compile(r"\bAGPL|Affero", re.I), "AGPL", COPYLEFT),
    (re.compile(r"\bLGPL|Lesser\s+General", re.I), "LGPL", WEAK_COPYLEFT),
    (re.compile(r"\bGPL|General\s+Public\s+License", re.I), "GPL", COPYLEFT),
    (re.compile(r"\bMPL|Mozilla", re.I), "MPL", WEAK_COPYLEFT),
    (re.compile(r"\bEPL|Eclipse", re.I), "EPL", WEAK_COPYLEFT),
    (re.compile(r"Apache", re.I), "Apache", PERMISSIVE),
    (re.compile(r"\bBSD", re.I), "BSD", PERMISSIVE),
    (re.compile(r"\bMIT\b", re.I), "MIT", PERMISSIVE),
    (re.compile(r"\bBSL|Boost", re.I), "BSL", PERMISSIVE),
    (re.compile(r"\bZlib\b", re.I), "Zlib", PERMISSIVE),
    (re.compile(r"\bISC\b", re.I), "ISC", PERMISSIVE),
    (re.compile(r"Unlicense|Public\s+Domain|CC0", re.I), "Public-Domain", PERMISSIVE),
    (re.compile(r"Proprietary|All\s+rights\s+reserved|Closed", re.I), "Proprietary", PROPRIETARY),
)
# the text of a LICENSE file
_TEXT_RULES = (
    (re.compile(r"GNU\s+AFFERO\s+GENERAL\s+PUBLIC\s+LICENSE", re.I), "AGPL", COPYLEFT),
    (re.compile(r"GNU\s+LESSER\s+GENERAL\s+PUBLIC\s+LICENSE", re.I), "LGPL", WEAK_COPYLEFT),
    (re.compile(r"GNU\s+GENERAL\s+PUBLIC\s+LICENSE", re.I), "GPL", COPYLEFT),
    (re.compile(r"Mozilla\s+Public\s+License", re.I), "MPL", WEAK_COPYLEFT),
    (re.compile(r"Eclipse\s+Public\s+License", re.I), "EPL", WEAK_COPYLEFT),
    (re.compile(r"Apache\s+License", re.I), "Apache", PERMISSIVE),
    (re.compile(r"Redistribution\s+and\s+use\s+in\s+source\s+and\s+binary\s+forms", re.I), "BSD", PERMISSIVE),
    (re.compile(r"Permission\s+is\s+hereby\s+granted,\s+free\s+of\s+charge", re.I), "MIT", PERMISSIVE),
    (re.compile(r"Boost\s+Software\s+License", re.I), "BSL", PERMISSIVE),
    (re.compile(r"This\s+is\s+free\s+and\s+unencumbered\s+software", re.I), "Public-Domain", PERMISSIVE),
    (re.compile(r"All\s+rights\s+reserved", re.I), "Proprietary", PROPRIETARY),
)
_VERSIONED = {"GPL", "LGPL", "AGPL", "Apache", "MPL", "EPL", "BSL"}
_TAG_VERSION = re.compile(r"(?:v|version\s*|-|\s)(\d)(?:\.(\d))?", re.I)
_TEXT_VERSION = re.compile(r"Version\s+(\d)(?:\.(\d))?", re.I)
_TODO = re.compile(r"^\s*(?:TODO|TBD|none|unknown)\b", re.I)


@dataclass
class License:
    """What is known about the license of one package of the foreign project."""
    package: str
    declared: List[str] = field(default_factory=list)       # <license> tags as written
    ids: List[str] = field(default_factory=list)            # what Studio made of them: Apache-2.0, BSD, GPL-3.0
    file: str = ""                                          # LICENSE / COPYING, relative to the foreign root
    file_id: str = ""                                       # what the file looks like
    notice: str = ""                                        # NOTICE (Apache asks to keep it)
    family: str = UNKNOWN                                   # the most demanding one
    problems: List[str] = field(default_factory=list)

    @property
    def level(self) -> str:
        if any(p in DANGER_PROBLEMS for p in self.problems):
            return DANGER
        return WARN if self.problems else OK

    @property
    def shown(self) -> str:
        """The license as one line for the report."""
        return " / ".join(self.ids or self.declared) or self.file_id


def _identify(text: str, rules, version_re) -> tuple:
    """(id, family) or ("", UNKNOWN)."""
    for pattern, name, family in rules:
        match = pattern.search(text)
        if not match:
            continue
        if name == "BSD" and rules is _TEXT_RULES:
            name = "BSD-3-Clause" if re.search(r"Neither\s+the\s+name", text, re.I) else "BSD-2-Clause"
        elif name == "BSD":
            clause = re.search(r"([234])[\s-]*Clause", text, re.I)
            name = f"BSD-{clause.group(1)}-Clause" if clause else "BSD"
        elif name in _VERSIONED:
            version = version_re.search(text[match.start():] if rules is _TAG_RULES else text)
            if version:
                name = f"{name}-{version.group(1)}.{version.group(2) or 0}"
        return name, family
    return "", UNKNOWN


def identify_tag(tag: str) -> tuple:
    return _identify(tag, _TAG_RULES, _TAG_VERSION)


def identify_text(text: str) -> tuple:
    return _identify(text[:_LICENSE_BYTES], _TEXT_RULES, _TEXT_VERSION)


def _base(license_id: str) -> str:
    return license_id.split("-")[0].lower()


_FAMILY_ORDER = (UNKNOWN, PERMISSIVE, WEAK_COPYLEFT, PROPRIETARY, COPYLEFT)


def _nearest(folder: str, root: str, names) -> str:
    """The first of the names in the folder or a folder above it, up to the root; absolute path or ""."""
    folder, root = os.path.abspath(folder), os.path.abspath(root)
    while True:
        try:
            present = {n.lower(): n for n in os.listdir(folder)}
        except OSError:
            present = {}
        for name in names:
            if name.lower() in present and os.path.isfile(os.path.join(folder, present[name.lower()])):
                return os.path.join(folder, present[name.lower()])
        parent = os.path.dirname(folder)
        if folder == root or parent == folder or not folder.startswith(root):
            return ""
        folder = parent


def _read_text(path: str) -> str:
    try:
        return fp.read_source(path)[0]
    except (OSError, ValueError):
        return ""


def package_license(root: str, package: str, package_dir: str) -> License:
    """The license of a package: its <license> tags and the nearest LICENSE file, and what they disagree on."""
    result = License(package)
    try:
        tags = ET.parse(os.path.join(package_dir, "package.xml")).getroot().findall("license")
    except (ET.ParseError, OSError):
        tags = []
    families = []
    for tag in tags:
        text = " ".join((tag.text or "").split())
        if not text or _TODO.match(text):
            continue                                     # the ros2 pkg create default: TODO: License declaration
        result.declared.append(text)
        license_id, family = identify_tag(text)
        if license_id:
            result.ids.append(license_id)
            families.append(family)
        elif LICENSE_UNRECOGNIZED not in result.problems:
            result.problems.append(LICENSE_UNRECOGNIZED)

    found = _nearest(package_dir, root, _LICENSE_FILES)
    if found and result.ids and not _within(found, package_dir):
        # a repository-wide file above the package: the package's own tag is more specific
        above_id = identify_text(_read_text(found))[0]
        if above_id and _base(above_id) not in {_base(i) for i in result.ids}:
            found = ""
    if found:
        result.file = os.path.relpath(found, root).replace(os.sep, "/")
        result.file_id, file_family = identify_text(_read_text(found))
        if result.file_id:
            families.append(file_family)
            if result.ids and _base(result.file_id) not in {_base(i) for i in result.ids}:
                result.problems.append(LICENSE_MISMATCH)
        elif not result.ids and LICENSE_UNRECOGNIZED not in result.problems:
            result.problems.append(LICENSE_UNRECOGNIZED)
    notice = _nearest(package_dir, root, _NOTICE_FILES)
    if notice:
        result.notice = os.path.relpath(notice, root).replace(os.sep, "/")

    if not result.declared and not result.file:
        result.problems.append(NO_LICENSE)
    result.family = max(families, key=_FAMILY_ORDER.index) if families else UNKNOWN
    extra = {COPYLEFT: LICENSE_COPYLEFT, PROPRIETARY: LICENSE_PROPRIETARY, WEAK_COPYLEFT: LICENSE_WEAK}
    if result.family in extra:
        result.problems.insert(0, extra[result.family])
    return result


# ---------- what the node needs ----------

_INCLUDE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*([<"])([^>"\n]+)[>"]', re.M)
_PLUGINS = re.compile(r"\bpluginlib::ClassLoader\b|\bcreateSharedInstance\b|\bcreateUniqueInstance\b"
                      r"|\bBT::BehaviorTreeFactory\b|\bregisterFromPlugin\b")
_SYSTEM_HEADS = {"sys", "arpa", "net", "netinet", "linux", "bits", "asm", "GL", "X11"}
_DEPEND_TAGS = ("depend", "build_depend", "exec_depend", "build_export_depend")


@dataclass
class TransferPlan:
    root: str                                    # the foreign project
    node: str                                    # node id on the map
    node_name: str
    package: str
    package_dir: str                             # relative to root
    language: str
    files: List[str] = field(default_factory=list)            # relative to the package folder
    entry: str = ""                                           # the file with main(), relative to the package
    entry_copy: str = ""                                      # its path in the copy: main.cpp gets a real name
    deps: List[str] = field(default_factory=list)             # used by the code, declared in the copy
    project_deps: List[str] = field(default_factory=list)     # of them: packages of the same foreign project
    declared_only: List[str] = field(default_factory=list)    # in package.xml, but no include of them seen
    unknown_includes: List[str] = field(default_factory=list)  # "pkg/x.hpp": no package by that name
    missing: List[str] = field(default_factory=list)          # local includes not found: "file: include"
    licenses: List[License] = field(default_factory=list)     # of the package and of project_deps
    license_files: List[str] = field(default_factory=list)    # LICENSE / NOTICE to copy, relative to root
    notes: List[str] = field(default_factory=list)            # no_main, plugins, python_imports, too_many
    ros_name: str = ""
    ports: List[dict] = field(default_factory=list)           # topics for the canvas node: mode, name, topic, type
    other_interfaces: int = 0                                 # services and actions: no ports for them yet

    @property
    def license(self) -> License:
        return self.licenses[0]

    @property
    def level(self) -> str:
        levels = [lic.level for lic in self.licenses]
        return DANGER if DANGER in levels else WARN if WARN in levels else OK

    @property
    def target(self) -> str:
        """Folder of the copy, relative to src/ of the Studio project."""
        return f"{FOREIGN_DIR}/{self.package}"


def _package_deps(package_dir: str) -> List[str]:
    try:
        root = ET.parse(os.path.join(package_dir, "package.xml")).getroot()
    except (ET.ParseError, OSError):
        return []
    names = []
    for tag in _DEPEND_TAGS:
        for el in root.findall(tag):
            name = (el.text or "").strip()
            if name and name not in names:
                names.append(name)
    return names


def _cpp_closure(start: List[str], package_dir: str, plan: TransferPlan, packages: Dict[str, str],
                 declared: List[str], used: List[str]) -> List[str]:
    """Files of the package reachable from start by includes, with the .cpp next to each header."""
    from core.generators.dependency_resolver import DependencyResolver
    resolver = DependencyResolver()
    include_roots = [os.path.join(package_dir, "include"), package_dir, os.path.join(package_dir, "src")]
    sources_by_stem: Dict[str, List[str]] = {}
    for folder, dirs, files in os.walk(package_dir):
        dirs[:] = [d for d in dirs if d not in fp.SKIP_DIRS and d not in fp.TEST_DIRS and not d.startswith(".")]
        for name in files:
            if name.lower().endswith(fp.CPP_SOURCES):
                sources_by_stem.setdefault(os.path.splitext(name)[0], []).append(os.path.join(folder, name))

    found: List[str] = []
    queue = [os.path.abspath(p) for p in start]
    while queue:
        current = queue.pop(0)
        if current in found:
            continue
        found.append(current)
        if len(found) > MAX_FILES:
            break
        try:
            text = fp._strip_cpp_comments(fp.read_source(current)[0])
        except (OSError, ValueError):
            continue
        for quote, include in _INCLUDE.findall(text):
            include = include.strip()
            places = ([os.path.dirname(current)] if quote == '"' else []) + include_roots
            local = next((os.path.normpath(os.path.join(p, include)) for p in places
                          if os.path.isfile(os.path.join(p, include))), None)
            if local and _within(local, package_dir):
                queue.append(local)
                if local.lower().endswith(fp.CPP_HEADERS):
                    stem = os.path.splitext(os.path.basename(local))[0]
                    queue += [s for s in sources_by_stem.get(stem, []) if not fp._CPP_MAIN.search(_text(s))]
                continue
            head = include.split("/")[0]
            if head == plan.package:
                plan.missing.append(f"{_rel(current, package_dir)}: {include}")
            elif "/" not in include or head in _SYSTEM_HEADS:
                continue                                    # <memory>, <sys/types.h>: the toolchain has them
            elif head in packages or head in declared:
                if head not in used:
                    used.append(head)
            elif not resolver.resolve_include(include) and head not in plan.unknown_includes:
                plan.unknown_includes.append(head)
        if _PLUGINS.search(text) and "plugins" not in plan.notes:
            plan.notes.append("plugins")
    return found


def _within(path: str, parent: str) -> bool:
    path, parent = os.path.normcase(os.path.abspath(path)), os.path.normcase(os.path.abspath(parent))
    return path == parent or path.startswith(parent.rstrip(os.sep) + os.sep)


def _text(path: str) -> str:
    try:
        return fp._strip_cpp_comments(fp.read_source(path)[0])
    except (OSError, ValueError):
        return ""


def _rel(path: str, base: str) -> str:
    return os.path.relpath(path, base).replace(os.sep, "/")


_GENERIC_ENTRY = {"main", "node", "run", "app"}


def _entry_copy(entry: str, node: fp.ForeignNode, files: List[str]) -> str:
    """Studio names an executable after its file: src/main.cpp of Nav2 would become 'main' and clash with
    the next one. Such a file is copied as <executable>.cpp (or <executable>_node.cpp if that is taken)."""
    folder, name = os.path.split(entry)
    stem, ext = os.path.splitext(name)
    if stem.lower() not in _GENERIC_ENTRY:
        return entry
    wanted = re.sub(r"\W", "_", node.executable or node.name).strip("_") or stem
    for candidate in (wanted, f"{wanted}_node"):
        path = "/".join(p for p in (folder, candidate + ext) if p)
        if path not in files:
            return path
    return entry


def port_name(topic: str) -> str:
    """The name Studio gives a port of a topic (file_watcher does the same): its last segment."""
    return topic.rstrip("/").split("/")[-1] or topic


def canvas_ports(node: fp.ForeignNode) -> tuple:
    """(ports, number of services and actions): topics as the map shows them, with launch remaps and
    names seen on the running system, for the node Studio puts on its canvas."""
    ports, seen, other = [], set(), 0
    for endpoint in node.endpoints:
        if endpoint.kind not in (fp.PUB, fp.SUB):
            other += 1
            continue
        if not endpoint.resolved:
            continue
        topic = node.full_name(endpoint.name)
        mode = "pub" if endpoint.kind == fp.PUB else "sub"
        if (mode, port_name(topic)) in seen:
            continue
        seen.add((mode, port_name(topic)))
        ports.append({"mode": mode, "name": port_name(topic), "topic": topic, "type": endpoint.msg_type})
    return ports, other


def batch_wires(items: List[dict]) -> List[tuple]:
    """Wires between nodes moved together: (index of publisher, its port, index of subscriber, its port)
    for every topic one of them publishes and another subscribes to, as on the map."""
    wires = []
    for i, source in enumerate(items):
        for out in source.get("ports", []):
            if out.get("mode") != "pub":
                continue
            for j, target in enumerate(items):
                if j == i:
                    continue
                for inp in target.get("ports", []):
                    if inp.get("mode") == "sub" and inp.get("topic") == out.get("topic"):
                        wires.append((i, out["name"], j, inp["name"]))
    return wires


def plan_transfer(fmap: fp.ForeignMap, node_id: str, shown: Optional[fp.ForeignMap] = None) -> TransferPlan:
    """What moving this node takes. shown: the map as the window shows it (with a launch file and the live
    graph), where the ports come from. Raises KeyError for a node not on the map, ValueError for one
    without a package."""
    node = next((n for n in fmap.nodes if n.id == node_id), None)
    if node is None:
        raise KeyError(node_id)
    if not node.package or node.package not in fmap.packages:
        raise ValueError(node_id)
    root = fmap.root
    package_rel = fmap.packages[node.package]
    package_dir = os.path.normpath(os.path.join(root, package_rel))
    plan = TransferPlan(root, node.id, node.name, node.package, package_rel, node.language)
    as_shown = next((n for n in shown.nodes if n.id == node_id), node) if shown is not None else node
    plan.ros_name = as_shown.ros_name or as_shown.name
    plan.ports, plan.other_interfaces = canvas_ports(as_shown)
    declared = _package_deps(package_dir)
    used: List[str] = []
    main_file = os.path.join(root, node.file)

    if node.language == "python":
        closure = import_closure.compute(main_file, [package_dir])
        files = [os.path.normpath(os.path.join(package_dir, rel)) for rel in closure.local]
        files = [f for f in files if _within(f, package_dir)]
        for name in sorted(closure.third_party | closure.optional):
            if name in fmap.packages or name in declared:
                used.append(name)
        if len(files) > 1 and any(os.path.dirname(f) != os.path.dirname(main_file) for f in files):
            plan.notes.append("python_imports")
        plan.entry = _rel(main_file, package_dir)
    else:
        start = [main_file]
        has_main = bool(fp._CPP_MAIN.search(_text(main_file)))
        if not has_main:                              # a node class: its main() is a launcher in the package
            stem = os.path.splitext(os.path.basename(node.file))[0]
            for launcher in fmap.launchers:
                full = os.path.join(root, launcher)
                if not _within(full, package_dir):
                    continue
                reached = _cpp_closure([full], package_dir, TransferPlan(root, "", "", node.package, "", "cpp"),
                                       fmap.packages, declared, [])
                if os.path.abspath(main_file) in reached or any(
                        os.path.splitext(os.path.basename(f))[0] == stem for f in reached[1:]):
                    start.append(full)
                    plan.entry = _rel(full, package_dir)
                    break
        else:
            plan.entry = _rel(main_file, package_dir)
        files = _cpp_closure(start, package_dir, plan, fmap.packages, declared, used)
        if not plan.entry:
            plan.notes.append("no_main")

    if len(files) > MAX_FILES:
        plan.notes.append("too_many")
        files = files[:MAX_FILES]
    plan.files = sorted(_rel(f, package_dir) for f in files)
    plan.entry_copy = _entry_copy(plan.entry, node, plan.files) if plan.entry else ""
    plan.deps = sorted(d for d in used if d != node.package)
    plan.project_deps = [d for d in plan.deps if d in fmap.packages]
    plan.declared_only = [d for d in declared if d not in used and d != node.package
                          and not d.startswith(("ament_", "rosidl_"))]

    plan.licenses = [package_license(root, node.package, package_dir)]
    for dep in plan.project_deps:          # declared, not copied, but it is the same project's code
        plan.licenses.append(package_license(root, dep, os.path.join(root, fmap.packages[dep])))
    own = plan.license
    plan.license_files = [f for f in (own.file, own.notice) if f]
    return plan


# ---------- copying ----------

@dataclass
class TransferResult:
    added: List[str] = field(default_factory=list)          # relative to src/
    identical: List[str] = field(default_factory=list)
    replaced: List[str] = field(default_factory=list)
    kept: List[str] = field(default_factory=list)           # differs, left as it was
    failed: Dict[str, str] = field(default_factory=dict)
    green: List[str] = field(default_factory=list)
    trash_dir: Optional[str] = None


def _copies(plan: TransferPlan) -> List[tuple]:
    """(source path, path relative to src/ of the Studio project)."""
    package_dir = os.path.join(plan.root, plan.package_dir)
    renamed = {plan.entry: plan.entry_copy} if plan.entry_copy else {}
    pairs = [(os.path.join(package_dir, *f.split("/")), f"{plan.target}/{renamed.get(f, f)}") for f in plan.files]
    for rel in plan.license_files:
        pairs.append((os.path.join(plan.root, *rel.split("/")), f"{plan.target}/{os.path.basename(rel)}"))
    return pairs


def conflicts(project_dir: str, plan: TransferPlan) -> List[str]:
    """Files the Studio project already has at those paths, with different content."""
    src = ProjectLayout(project_dir).src
    found = []
    for source, rel in _copies(plan):
        target = os.path.join(src, *rel.split("/"))
        if os.path.isfile(target) and _read(target) != _read(source):
            found.append(rel)
    return found


def _read(path: str) -> bytes:
    try:
        with open(path, "rb") as f:
            return f.read()
    except OSError:
        return b""


def apply_transfer(project_dir: str, plan: TransferPlan, replace: bool = False) -> TransferResult:
    src = ProjectLayout(project_dir).src
    result = TransferResult()
    for source, rel in _copies(plan):
        target = os.path.join(src, *rel.split("/"))
        try:
            data = _read(source) if os.path.isfile(source) else None
            if data is None:
                raise OSError("not found")
            if os.path.isfile(target):
                if _read(target) == data:
                    result.identical.append(rel)
                    continue
                if not replace:
                    result.kept.append(rel)
                    continue
                result.trash_dir = result.trash_dir or generated_files.new_trash_dir(project_dir)
                generated_files.move_to_trash(src, rel, result.trash_dir)
                result.replaced.append(rel)
            else:
                result.added.append(rel)
            os.makedirs(os.path.dirname(target), exist_ok=True)
            with open(target, "wb") as f:
                f.write(data)
        except OSError as e:
            result.failed[rel] = str(e)

    marks = build_marks.load(project_dir)
    if plan.target not in marks:
        marks[plan.target] = build_marks.YELLOW
    if plan.entry:
        entry = f"{plan.target}/{plan.entry_copy or plan.entry}"
        if entry not in result.failed:
            marks[entry] = build_marks.GREEN
            result.green.append(entry)
    build_marks.save(project_dir, marks)
    _save_record(project_dir, plan)
    return result


# ---------- what the generator reads back ----------

def _records_path(project_dir: str) -> str:
    return os.path.join(ProjectLayout(project_dir).blueprint, RECORDS_FILE)


def load_records(project_dir: str) -> List[dict]:
    """Transfers whose copy is still in src/foreign/ (a deleted copy no longer adds dependencies)."""
    try:
        with open(_records_path(project_dir), "r", encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        return []
    if not isinstance(data, list):
        return []
    src = ProjectLayout(project_dir).src
    return [r for r in data if isinstance(r, dict) and isinstance(r.get("target"), str)
            and os.path.isdir(os.path.join(src, *r["target"].split("/")))]


def _save_record(project_dir: str, plan: TransferPlan) -> None:
    try:
        with open(_records_path(project_dir), "r", encoding="utf-8") as f:
            records = json.load(f)
        records = records if isinstance(records, list) else []
    except (OSError, ValueError):
        records = []
    record = {"package": plan.package, "target": plan.target, "origin": plan.root, "node": plan.node,
              "entry": plan.entry_copy or plan.entry, "files": plan.files, "deps": plan.deps,
              "licenses": plan.license.ids or ([plan.license.file_id] if plan.license.file_id else []),
              "license_files": plan.license_files, "ros_name": plan.ros_name, "ports": plan.ports}
    records = [r for r in records if not (isinstance(r, dict) and r.get("target") == plan.target
                                          and r.get("node") == plan.node)] + [record]
    os.makedirs(os.path.dirname(_records_path(project_dir)), exist_ok=True)
    with open(_records_path(project_dir), "w", encoding="utf-8") as f:
        json.dump(records, f, indent=2, ensure_ascii=False)


_SAFE_DEP = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")


def transferred_deps(project_dir: str) -> List[str]:
    return sorted({d for r in load_records(project_dir) for d in r.get("deps", [])
                   if isinstance(d, str) and _SAFE_DEP.match(d)})


def transferred_licenses(project_dir: str) -> List[str]:
    return sorted({lic for r in load_records(project_dir) for lic in r.get("licenses", [])
                   if isinstance(lic, str) and re.match(r"^[\w.+-]+$", lic)})
