"""
Adding files from outside to a project (drag and drop onto the canvas).

Where a file goes:   .cpp/.cc/.cxx and headers -> src/cpp, .py -> src/python,
                     *.launch.py -> src/launch, anything else -> src/. A folder -> src/<name>.
What it becomes:     a text file gets a green mark (a node on the canvas), a folder a yellow one
                     (goes into CMake, no node for each file), a binary file only lies in the project.

The sources are never changed. A file that would be replaced goes to .blueprint/trash/.
No Qt, no docker.
"""
import os
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from core import build_marks, generated_files
from core.layout import ProjectLayout

HEADER_EXT = (".h", ".hpp", ".hh", ".hxx")
SKIPPED_DIRS = ("__pycache__",)
RESERVED_DIRS = ("cpp", "python", "launch")     # Studio owns them: a mark on them changes what gets built
MAX_NODE_BYTES = 1_000_000                       # node code is stored in state.yaml
_SAFE_CODE_PATH = re.compile(r"^[A-Za-z0-9_./+-]+$")   # a CMake target and a launch entry come from it


@dataclass
class _Item:
    source: str
    rel: str
    data: bytes
    converted: bool
    mark: bool          # the dropped thing itself, not a file inside a dropped folder


@dataclass
class ImportPlan:
    items: List[_Item] = field(default_factory=list)            # new files
    conflicts: List[_Item] = field(default_factory=list)        # the project has a different file there
    identical: List[_Item] = field(default_factory=list)        # the project already has the same file
    inside: List[str] = field(default_factory=list)             # files already under src/: only a mark
    folder_marks: List[str] = field(default_factory=list)
    rejected_names: List[str] = field(default_factory=list)     # code files with an unusable name
    refused: List[str] = field(default_factory=list)            # the project itself, reserved folders
    foreign: List[str] = field(default_factory=list)            # code in a language the project lacks


@dataclass
class ImportResult:
    added: List[str] = field(default_factory=list)
    replaced: List[str] = field(default_factory=list)
    kept: List[str] = field(default_factory=list)
    identical: List[str] = field(default_factory=list)
    converted: List[str] = field(default_factory=list)
    green: List[str] = field(default_factory=list)
    failed: Dict[str, str] = field(default_factory=dict)
    trash_dir: Optional[str] = None


def destination(name: str) -> str:
    """Path relative to src/ for a dropped file."""
    lower = name.lower()
    if lower.endswith(".launch.py"):
        return f"launch/{name}"
    ext = os.path.splitext(lower)[1]
    if ext in build_marks.SOURCE_EXT or ext in HEADER_EXT:
        return f"cpp/{name}"
    if ext == ".py":
        return f"python/{name}"
    return name


def _is_code(rel: str) -> bool:
    return os.path.splitext(rel)[1].lower() in (*build_marks.SOURCE_EXT, *HEADER_EXT, ".py")


def _prepared(path: str, rel: str):
    """
    (bytes to write, converted). Code must be UTF-8: the build scanner and the node read it that way,
    and one cp1251 file in src/cpp failed the whole Save. Other files stay byte for byte.
    """
    with open(path, "rb") as f:
        raw = f.read()
    if not _is_code(rel):
        return raw, False
    if raw[:2] in (b"\xff\xfe", b"\xfe\xff"):
        return raw.decode("utf-16").encode("utf-8"), True
    if b"\0" in raw:
        return raw, False
    try:
        raw.decode("utf-8")
        return raw, False
    except UnicodeDecodeError:
        pass
    for enc in ("cp1251", "latin-1"):       # latin-1 decodes anything
        try:
            return raw.decode(enc).encode("utf-8"), True
        except UnicodeDecodeError:
            continue


def can_be_node(data: bytes) -> bool:
    if len(data) > MAX_NODE_BYTES or b"\0" in data:
        return False
    try:
        data.decode("utf-8")
        return True
    except UnicodeDecodeError:
        return False


def _key(path: str) -> str:
    return os.path.normcase(os.path.realpath(path))


def _within(path: str, parent: str) -> bool:
    path, parent = _key(path), _key(parent)
    return path == parent or path.startswith(parent.rstrip(os.sep) + os.sep)


def _walk_folder(folder: str):
    """Files of a dropped folder (path, path relative to it), without hidden files and symlinks."""
    for root, dirs, files in os.walk(folder):
        dirs[:] = sorted(d for d in dirs if not d.startswith(".") and d not in SKIPPED_DIRS)
        for name in sorted(files):
            full = os.path.join(root, name)
            if not name.startswith(".") and not os.path.islink(full):
                yield full, os.path.relpath(full, folder).replace(os.sep, "/")


def plan_import(project_dir: str, paths: List[str], languages=("cpp", "python")) -> ImportPlan:
    src = ProjectLayout(project_dir).src
    plan = ImportPlan()
    seen = set()

    def add(source, rel, mark):
        if build_marks.node_language(rel) and not _SAFE_CODE_PATH.match(rel):
            plan.rejected_names.append(rel)
            return
        if rel in seen:                     # two dropped files aim at one path
            plan.rejected_names.append(rel)
            return
        seen.add(rel)
        lang = build_marks.node_language(rel)
        if mark and lang and lang not in languages:
            plan.foreign.append(rel)
        data, converted = _prepared(source, rel)
        item = _Item(source, rel, data, converted, mark)
        target = os.path.join(src, *rel.split("/"))
        if not os.path.exists(target):
            plan.items.append(item)
            return
        try:
            with open(target, "rb") as f:
                same = f.read() == data
        except OSError:
            same = False
        (plan.identical if same else plan.conflicts).append(item)

    for path in paths:
        name = os.path.basename(os.path.normpath(path))
        if _within(project_dir, path) or _within(src, path):
            plan.refused.append(path)       # the project or a folder that holds it
        elif _within(path, src):
            rel = build_marks.norm(os.path.relpath(os.path.realpath(path), os.path.realpath(src)))
            (plan.folder_marks if os.path.isdir(path) else plan.inside).append(rel)
        elif os.path.isdir(path):
            if name.lower() in RESERVED_DIRS or name.startswith("."):
                plan.refused.append(path)
                continue
            plan.folder_marks.append(name)
            for full, inner in _walk_folder(path):
                add(full, f"{name}/{inner}", False)
        elif os.path.isfile(path):
            add(path, destination(name), True)
    return plan


def apply_import(project_dir: str, plan: ImportPlan, replace: bool = False) -> ImportResult:
    src = ProjectLayout(project_dir).src
    result = ImportResult()
    marks = build_marks.load(project_dir)

    def write(item):
        target = os.path.join(src, *item.rel.split("/"))
        os.makedirs(os.path.dirname(target), exist_ok=True)
        with open(target, "wb") as f:
            f.write(item.data)
        if item.converted:
            result.converted.append(item.rel)

    def mark_green(rel, data):
        if can_be_node(data):
            marks[rel] = build_marks.GREEN
            result.green.append(rel)

    for item in plan.items:
        try:
            write(item)
        except OSError as e:
            result.failed[item.rel] = str(e)
            continue
        result.added.append(item.rel)
        if item.mark:
            mark_green(item.rel, item.data)

    for item in plan.conflicts:
        if not replace:
            result.kept.append(item.rel)
            continue
        try:
            result.trash_dir = result.trash_dir or generated_files.new_trash_dir(project_dir)
            generated_files.move_to_trash(src, item.rel, result.trash_dir)
            write(item)
        except OSError as e:
            result.failed[item.rel] = str(e)
            continue
        result.replaced.append(item.rel)
        if item.mark:
            mark_green(item.rel, item.data)

    for item in plan.identical:
        result.identical.append(item.rel)
        if item.mark:
            mark_green(item.rel, item.data)

    for rel in plan.inside:
        try:
            with open(os.path.join(src, *rel.split("/")), "rb") as f:
                mark_green(rel, f.read())
        except OSError as e:
            result.failed[rel] = str(e)

    for rel in plan.folder_marks:
        if rel not in marks:                # a green folder stays green
            marks[rel] = build_marks.YELLOW

    build_marks.save(project_dir, marks)
    return result
