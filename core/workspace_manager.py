import logging
import os
import json

class WorkspaceManager:
    # 1. User home folder
    USER_HOME = os.path.expanduser("~")
    
    # 2. Documents folder
    DOCUMENTS_DIR = os.path.join(USER_HOME, "Documents")
    
    # 3. Target folder for projects
    WORKSPACE_DIR = os.path.join(DOCUMENTS_DIR, "BlueprintStudioProjects")

    @staticmethod
    def get_workspace_root():
        """Returns the projects folder, creating it if needed."""
        if not os.path.exists(WorkspaceManager.WORKSPACE_DIR):
            try:
                os.makedirs(WorkspaceManager.WORKSPACE_DIR)
                logging.info(f"Created new workspace at: {WorkspaceManager.WORKSPACE_DIR}")
            except OSError as e:
                logging.warning(f"Error creating workspace: {e}")
                # fallback if permissions are a problem: create it next to the script
                fallback = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "BlueprintStudioProjects")
                fallback = os.path.abspath(fallback)
                if not os.path.exists(fallback):
                    os.makedirs(fallback)
                return fallback
                
        return WorkspaceManager.WORKSPACE_DIR

    @staticmethod
    def list_projects():
        root = WorkspaceManager.get_workspace_root()
        if not os.path.exists(root):
            return []
        # folders only
        return [d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d))]

    @staticmethod
    def create_project(project_name, project_type="python"):
        """
        Creates a new project with the full ROS 2 package structure.
        project_type: 'python', 'cpp' or 'mixed'
        """
        root = WorkspaceManager.get_workspace_root()
        path = os.path.join(root, project_name)
        
        if os.path.exists(path):
            raise FileExistsError(f"Project '{project_name}' already exists!")
            
        # 1. Folder structure
        os.makedirs(path)
        # Layout: everything ROS 2 lives in src/ (CMakeLists/package.xml/launch are created by
        # ProjectManager.save_project), next to it only docker/ and .blueprint/.
        from core.layout import ProjectLayout
        lay = ProjectLayout(path)
        os.makedirs(lay.src)
        os.makedirs(lay.launch)
        os.makedirs(lay.docker)
        os.makedirs(lay.blueprint)  # editor metadata

        # 2. Blueprint config
        config = {
            "name": project_name,
            "type": project_type,
            "version": "1.0.0"
        }
        
        with open(os.path.join(path, "project_config.json"), 'w', encoding='utf-8') as f:
            json.dump(config, f, indent=4)

        # 3. Docker template only; no root CMakeLists/package.xml any more.
        WorkspaceManager._create_docker_template(path, project_name)

        return path

    @staticmethod
    def get_project_type(project_path):
        """
        Reads the project type from the config or guesses it from the files.
        """
        config_path = os.path.join(project_path, "project_config.json")
        if os.path.exists(config_path):
            try:
                with open(config_path, 'r') as f:
                    data = json.load(f)
                    return data.get("type", "python")
            except:
                pass
        
        # old projects (no config): guess
        src_dir = os.path.join(project_path, "src")
        if os.path.exists(src_dir):
            for f in os.listdir(src_dir):
                if f.endswith('.cpp'):
                    return "cpp"
        
        return "python"

    # --- FILE GENERATORS ---


    @staticmethod
    def _create_docker_template(path, name):
        # base compose for Docker
        content = f"""version: '3'
services:
  {name}_node:
    image: osrf/ros:humble-desktop
    volumes:
      - ./:/ros2_ws/src/{name}
    working_dir: /ros2_ws
    command: bash -c "colcon build && source install/setup.bash && ros2 launch {name} deployment.launch.py"
    network_mode: host
    privileged: true
"""
        with open(os.path.join(path, "docker", "docker-compose.yaml"), "w", encoding='utf-8') as f:
            f.write(content)