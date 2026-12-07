"""Project launch file generator. Pure logic: no Qt, no ui/."""
import os

CONTAINER_PYTHON_DIR = "/root/ros2_ws/src/user_project/python"
# src/config/params.yaml as seen in the session container (written by the Parameters window)
CONTAINER_PARAMS_FILE = "/root/ros2_ws/src/user_project/config/params.yaml"


def _moved(node) -> bool:
    """Code moved from another project (src/foreign/, code_transfer) keeps the ROS name its code gives:
    other nodes of that project (a Nav2 lifecycle manager) find it by that name, not by the file name."""
    rel = (node.get('relpath') or '').replace('\\', '/')
    return rel.startswith(('foreign/', '../foreign/'))


class LaunchCompiler:
    def __init__(self, scripts, package_name):
        self.scripts = scripts
        self.package_name = package_name

    def compile(self):
        r = repr  # escapes quotes/unicode in string literals correctly
        code = "import os\n"
        code += "from launch import LaunchDescription\n"
        code += "from launch_ros.actions import Node\n"
        code += "from launch.actions import ExecuteProcess\n\n"
        code += f"PARAMS_FILE = {r(CONTAINER_PARAMS_FILE)}\n\n"
        code += "def generate_launch_description():\n"
        code += "    ld = LaunchDescription()\n"
        code += "    # values saved from the Parameters window; checked at launch time, not at generation\n"
        code += "    params = [PARAMS_FILE] if os.path.exists(PARAMS_FILE) else []\n\n"

        cpp_nodes = [s for s in self.scripts if s['language'] == 'cpp']
        py_nodes = [s for s in self.scripts if s['language'] == 'python']

        if cpp_nodes:
            code += "    # === C++ NODES (Compiled) ===\n"
            for node in cpp_nodes:
                exec_name = os.path.splitext(node['filename'])[0]
                code += "    ld.add_action(Node(\n"
                code += f"        package={r(self.package_name)},\n"
                code += f"        executable={r(exec_name)},\n"
                if not _moved(node):
                    code += f"        name={r(exec_name)},\n"
                code += "        parameters=params,\n"
                code += "        output='screen',\n"
                code += "        emulate_tty=True\n"
                code += "    ))\n\n"

        if py_nodes:
            code += "    # === PYTHON NODES (Direct Scripts) ===\n"
            for node in py_nodes:
                path = os.path.normpath(f"{CONTAINER_PYTHON_DIR}/{node.get('relpath') or node['filename']}").replace(os.sep, "/")
                code += "    ld.add_action(ExecuteProcess(\n"
                code += f"        cmd=['python3', '-u', {r(path)}]"
                code += " + (['--ros-args', '--params-file', PARAMS_FILE] if params else []),\n"
                code += "        output='screen',\n"
                code += "        shell=True,\n"
                code += "        emulate_tty=True\n"
                code += "    ))\n\n"

        code += "    return ld\n"
        return code


def group_files(created_files):
    """{group: [files]}: groups in order of first appearance, default 'main'."""
    groups = {}
    for cf in created_files:
        groups.setdefault(cf.get('group', 'main'), []).append(cf)
    return groups


def build_launch_files(created_files, package_name):
    """
    Pure function: {file_name: content} for all launch files of the project:
    the shared project_launch.py and one <group>_launch.py per deploy group.
    """
    out = {"project_launch.py": LaunchCompiler(created_files, package_name).compile()}
    for gname, gfiles in group_files(created_files).items():
        out[f"{gname}_launch.py"] = LaunchCompiler(gfiles, package_name).compile()
    return out


def write_launch_files(launch_dir, created_files, package_name):
    """Writes the launch files into launch_dir and cleans __pycache__. Returns the groups (for compose)."""
    import shutil
    os.makedirs(launch_dir, exist_ok=True)
    pycache = os.path.join(launch_dir, "__pycache__")
    if os.path.isdir(pycache):
        shutil.rmtree(pycache, ignore_errors=True)
    files = build_launch_files(created_files, package_name)
    for name, content in files.items():
        with open(os.path.join(launch_dir, name), 'w', encoding='utf-8') as f:
            f.write(content)
    remove_stale_group_launches(launch_dir, set(files))
    return group_files(created_files)


_GENERATED_HEADER = ("import os\nfrom launch import LaunchDescription\n"
                     "from launch_ros.actions import Node\nfrom launch.actions import ExecuteProcess\n")


def remove_stale_group_launches(launch_dir, keep):
    """
    Removes <group>_launch.py of deleted groups. Only files with the header the generator
    writes itself are touched: hand-written launch files stay.
    """
    removed = []
    try:
        names = os.listdir(launch_dir)
    except OSError:
        return removed
    for name in names:
        if not name.endswith("_launch.py") or name in keep:
            continue
        path = os.path.join(launch_dir, name)
        try:
            with open(path, 'r', encoding='utf-8') as f:
                head = f.read(len(_GENERATED_HEADER))
            if head == _GENERATED_HEADER:
                os.remove(path)
                removed.append(name)
        except OSError:
            pass
    return removed
