"""Moving one node of a foreign project into a Studio project: files, dependencies, license, build files."""
import hashlib
import json
import os

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6 import QtWidgets  # noqa: E402

from core import build_marks  # noqa: E402
from core import code_transfer as ct  # noqa: E402
from core import foreign_project as fp  # noqa: E402
from core.generators import build_generator as bg  # noqa: E402

APACHE_TEXT = "                                 Apache License\n                           Version 2.0, January 2004\n"
GPL_TEXT = "                    GNU GENERAL PUBLIC LICENSE\n                       Version 3, 29 June 2007\n"
MIT_TEXT = "Permission is hereby granted, free of charge, to any person obtaining a copy\n"
BSD_TEXT = ("Redistribution and use in source and binary forms, with or without modification...\n"
            "Neither the name of the copyright holder nor the names of its contributors...\n")


def write(root, rel, text=""):
    path = root / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    return path


def package_xml(name, licenses=("Apache License 2.0",), depends=()):
    tags = "".join(f"<license>{lic}</license>" for lic in licenses)
    deps = "".join(f"<depend>{d}</depend>" for d in depends)
    return f"<package format='3'><name>{name}</name>{tags}{deps}</package>"


@pytest.fixture
def foreign(tmp_path):
    """A project with a node class in one package and a header library in another."""
    root = tmp_path / "foreign"
    write(root, "LICENSE", APACHE_TEXT)
    write(root, "robo/package.xml", package_xml("robo", depends=("rclcpp", "std_msgs", "helper_pkg", "angles")))
    write(root, "robo/CMakeLists.txt",
          "add_executable(thing_node src/main.cpp)\ninstall(TARGETS thing_node)\n")
    write(root, "robo/include/robo/thing.hpp",
          '#include <memory>\n#include <sys/types.h>\n#include "rclcpp/rclcpp.hpp"\n'
          '#include "std_msgs/msg/string.hpp"\n#include "helper_pkg/util.hpp"\n#include "robo/detail.hpp"\n'
          "class Thing : public rclcpp::Node {\npublic:\n  Thing();\n"
          "  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;\n};\n")
    write(root, "robo/include/robo/detail.hpp", "inline int detail() { return 1; }\n")
    write(root, "robo/src/thing.cpp",
          '#include "robo/thing.hpp"\nThing::Thing() : Node("thing") {\n'
          '  pub_ = create_publisher<std_msgs::msg::String>("chatter", 10);\n}\n')
    write(root, "robo/src/main.cpp",
          '#include "robo/thing.hpp"\nint main(int argc, char ** argv) {\n  rclcpp::init(argc, argv);\n'
          "  rclcpp::spin(std::make_shared<Thing>());\n}\n")
    write(root, "robo/src/unused.cpp", "int unused() { return 0; }\n")
    write(root, "robo/test/test_thing.cpp", '#include "robo/thing.hpp"\n')
    write(root, "helper_pkg/package.xml", package_xml("helper_pkg", licenses=("BSD-3-Clause",)))
    write(root, "helper_pkg/include/helper_pkg/util.hpp", "inline int util() { return 2; }\n")
    return root


@pytest.fixture
def studio(tmp_path):
    project = tmp_path / "studio_proj"
    (project / "src" / "cpp").mkdir(parents=True)
    (project / "src" / "launch").mkdir()
    return project


def plan_for(root, name="thing"):
    fmap = fp.scan_project(str(root))
    node = next(n for n in fmap.nodes if n.name == name)
    return ct.plan_transfer(fmap, node.id)


def digest(path):
    return hashlib.sha1(path.read_bytes()).hexdigest()


class TestLicenses:
    @pytest.mark.parametrize("tag, expected, family", [
        ("Apache License 2.0", "Apache-2.0", ct.PERMISSIVE),
        ("Apache-2.0", "Apache-2.0", ct.PERMISSIVE),
        ("BSD-3-Clause", "BSD-3-Clause", ct.PERMISSIVE),
        ("BSD", "BSD", ct.PERMISSIVE),
        ("MIT", "MIT", ct.PERMISSIVE),
        ("GPLv3", "GPL-3.0", ct.COPYLEFT),
        ("LGPL-2.1-or-later", "LGPL-2.1", ct.WEAK_COPYLEFT),
        ("AGPL-3.0", "AGPL-3.0", ct.COPYLEFT),
        ("Proprietary", "Proprietary", ct.PROPRIETARY),
        ("Something Else", "", ct.UNKNOWN),
    ])
    def test_tags(self, tag, expected, family):
        assert ct.identify_tag(tag) == (expected, family)

    @pytest.mark.parametrize("text, expected", [
        (APACHE_TEXT, "Apache-2.0"), (GPL_TEXT, "GPL-3.0"), (MIT_TEXT, "MIT"), (BSD_TEXT, "BSD-3-Clause"),
        ("GNU LESSER GENERAL PUBLIC LICENSE\nVersion 2.1, February 1999\n", "LGPL-2.1"),
    ])
    def test_license_files(self, text, expected):
        assert ct.identify_text(text)[0] == expected

    def test_tag_and_the_file_of_the_repository(self, foreign):
        lic = ct.package_license(str(foreign), "robo", str(foreign / "robo"))
        assert lic.ids == ["Apache-2.0"] and lic.file == "LICENSE" and lic.file_id == "Apache-2.0"
        assert lic.problems == [] and lic.level == ct.OK

    def test_no_license_at_all_is_the_strongest_warning(self, tmp_path):
        write(tmp_path, "p/package.xml", package_xml("p", licenses=("TODO: License declaration",)))
        lic = ct.package_license(str(tmp_path), "p", str(tmp_path / "p"))
        assert lic.declared == [] and lic.problems == [ct.NO_LICENSE] and lic.level == ct.DANGER

    def test_a_repository_file_does_not_override_the_package_tag(self, foreign):
        lic = ct.package_license(str(foreign), "helper_pkg", str(foreign / "helper_pkg"))
        assert lic.ids == ["BSD-3-Clause"] and lic.file == "" and lic.problems == []

    def test_tag_and_file_disagree(self, tmp_path):
        write(tmp_path, "p/package.xml", package_xml("p", licenses=("BSD",)))
        write(tmp_path, "p/COPYING", GPL_TEXT)
        lic = ct.package_license(str(tmp_path), "p", str(tmp_path / "p"))
        assert ct.LICENSE_MISMATCH in lic.problems and ct.LICENSE_COPYLEFT in lic.problems
        assert lic.family == ct.COPYLEFT and lic.level == ct.DANGER

    def test_weak_copyleft_warns_without_stopping(self, tmp_path):
        write(tmp_path, "p/package.xml", package_xml("p", licenses=("LGPL-2.1-or-later",)))
        lic = ct.package_license(str(tmp_path), "p", str(tmp_path / "p"))
        assert lic.problems == [ct.LICENSE_WEAK] and lic.level == ct.WARN

    def test_notice_is_found(self, tmp_path):
        write(tmp_path, "p/package.xml", package_xml("p"))
        write(tmp_path, "NOTICE", "Copyright 2020 Someone")
        assert ct.package_license(str(tmp_path), "p", str(tmp_path / "p")).notice == "NOTICE"


class TestPlan:
    def test_only_the_files_the_node_needs(self, foreign):
        plan = plan_for(foreign)
        assert plan.package == "robo" and plan.language == "cpp"
        assert plan.files == ["include/robo/detail.hpp", "include/robo/thing.hpp", "src/main.cpp", "src/thing.cpp"]

    def test_main_of_a_class_node_is_found_and_renamed(self, foreign):
        plan = plan_for(foreign)
        assert plan.entry == "src/main.cpp"
        assert plan.entry_copy == "src/thing_node.cpp"
        assert "no_main" not in plan.notes

    def test_dependencies(self, foreign):
        plan = plan_for(foreign)
        assert plan.deps == ["helper_pkg", "rclcpp", "std_msgs"]
        assert plan.project_deps == ["helper_pkg"]
        assert plan.declared_only == ["angles"]
        assert plan.unknown_includes == [] and plan.missing == []

    def test_license_of_the_node_and_of_project_dependencies(self, foreign):
        plan = plan_for(foreign)
        assert [lic.package for lic in plan.licenses] == ["robo", "helper_pkg"]
        assert plan.licenses[1].ids == ["BSD-3-Clause"]
        assert plan.license_files == ["LICENSE"] and plan.level == ct.OK

    def test_a_missing_own_header_is_reported(self, foreign):
        write(foreign, "robo/src/thing.cpp", '#include "robo/thing.hpp"\n#include "robo/gone.hpp"\n'
              'Thing::Thing() : Node("thing") {}\n')
        assert plan_for(foreign).missing == ["src/thing.cpp: robo/gone.hpp"]

    def test_plugins_are_noted(self, foreign):
        write(foreign, "robo/src/thing.cpp", '#include "robo/thing.hpp"\n'
              "pluginlib::ClassLoader<Base> loader(\"robo\", \"Base\");\nThing::Thing() : Node(\"thing\") {}\n")
        assert "plugins" in plan_for(foreign).notes

    def test_a_component_without_main(self, tmp_path):
        write(tmp_path, "LICENSE", MIT_TEXT)
        write(tmp_path, "c/package.xml", package_xml("c", licenses=()))
        write(tmp_path, "c/src/talker.cpp",
              '#include "rclcpp/rclcpp.hpp"\nclass Talker : public rclcpp::Node {\npublic:\n'
              '  Talker() : Node("talker") { create_publisher<String>("chatter", 10); }\n};\n'
              "RCLCPP_COMPONENTS_REGISTER_NODE(Talker)\n")
        plan = plan_for(tmp_path, "talker")
        assert plan.entry == "" and "no_main" in plan.notes
        assert plan.license.ids == [] and plan.license.file_id == "MIT" and plan.level == ct.OK

    def test_python_node(self, tmp_path):
        write(tmp_path, "py_pkg/package.xml", package_xml("py_pkg", depends=("rclpy", "std_msgs")))
        write(tmp_path, "py_pkg/py_pkg/__init__.py")
        write(tmp_path, "py_pkg/py_pkg/helpers.py", "X = 1\n")
        write(tmp_path, "py_pkg/py_pkg/talker.py",
              "import rclpy\nfrom std_msgs.msg import String\nfrom py_pkg import helpers\n"
              "class T(Node):\n    def __init__(self):\n        super().__init__('talker')\n"
              "        self.create_publisher(String, 'chatter', 10)\n")
        plan = plan_for(tmp_path, "talker")
        assert plan.files == ["py_pkg/__init__.py", "py_pkg/helpers.py", "py_pkg/talker.py"]
        assert plan.deps == ["rclpy", "std_msgs"] and plan.entry == "py_pkg/talker.py"


class TestApply:
    def test_copies_marks_and_keeps_the_original(self, foreign, studio):
        before = {p: digest(p) for p in foreign.rglob("*") if p.is_file()}
        result = ct.apply_transfer(str(studio), plan_for(foreign))
        assert sorted(result.added) == [
            "foreign/robo/LICENSE", "foreign/robo/include/robo/detail.hpp", "foreign/robo/include/robo/thing.hpp",
            "foreign/robo/src/thing.cpp", "foreign/robo/src/thing_node.cpp"]
        assert result.green == ["foreign/robo/src/thing_node.cpp"]
        assert build_marks.load(str(studio)) == {"foreign/robo": build_marks.YELLOW,
                                                 "foreign/robo/src/thing_node.cpp": build_marks.GREEN}
        assert {p: digest(p) for p in foreign.rglob("*") if p.is_file()} == before
        assert not (studio / "src" / "foreign" / "robo" / "src" / "unused.cpp").exists()

    def test_record_feeds_the_generator(self, foreign, studio):
        ct.apply_transfer(str(studio), plan_for(foreign))
        assert ct.transferred_deps(str(studio)) == ["helper_pkg", "rclcpp", "std_msgs"]
        assert ct.transferred_licenses(str(studio)) == ["Apache-2.0"]
        record = json.loads((studio / ".blueprint" / "transfers.json").read_text(encoding="utf-8"))[0]
        assert record["entry"] == "src/thing_node.cpp" and record["origin"] == str(foreign)

    def test_a_deleted_copy_no_longer_adds_dependencies(self, foreign, studio):
        import shutil
        ct.apply_transfer(str(studio), plan_for(foreign))
        shutil.rmtree(studio / "src" / "foreign" / "robo")
        assert ct.transferred_deps(str(studio)) == []

    def test_moving_again_replaces_one_record(self, foreign, studio):
        ct.apply_transfer(str(studio), plan_for(foreign))
        result = ct.apply_transfer(str(studio), plan_for(foreign))
        assert result.added == [] and len(result.identical) == 5
        assert len(ct.load_records(str(studio))) == 1

    def test_changed_files_are_kept_unless_replaced(self, foreign, studio):
        ct.apply_transfer(str(studio), plan_for(foreign))
        copy = studio / "src" / "foreign" / "robo" / "src" / "thing.cpp"
        copy.write_text("// my edit\n", encoding="utf-8")
        plan = plan_for(foreign)
        assert ct.conflicts(str(studio), plan) == ["foreign/robo/src/thing.cpp"]
        assert ct.apply_transfer(str(studio), plan).kept == ["foreign/robo/src/thing.cpp"]
        assert copy.read_text(encoding="utf-8") == "// my edit\n"
        result = ct.apply_transfer(str(studio), plan, replace=True)
        assert result.replaced == ["foreign/robo/src/thing.cpp"] and result.trash_dir
        assert "Thing::Thing" in copy.read_text(encoding="utf-8")


class TestBuildFiles:
    def test_cmake_and_package_xml_of_a_moved_node(self, foreign, studio):
        (studio / "src" / "cpp" / "mine.cpp").write_text(
            '#include "rclcpp/rclcpp.hpp"\nint main() { return 0; }\n', encoding="utf-8")
        ct.apply_transfer(str(studio), plan_for(foreign))
        apt, names = bg.generate_cpp_build_files(str(studio / "src"))
        cmake = (studio / "src" / "CMakeLists.txt").read_text(encoding="utf-8")
        assert names == {"mine", "thing_node"}
        assert "find_package(helper_pkg REQUIRED)" in cmake
        assert "foreign/robo/include " in cmake + " "
        assert ("add_executable(thing_node foreign/robo/src/thing_node.cpp foreign/robo/src/thing.cpp)"
                in cmake)
        mine = next(line for line in cmake.splitlines() if line.startswith("add_executable(mine"))
        assert "foreign/" not in mine                  # the foreign class does not go into every program
        xml = (studio / "src" / "package.xml").read_text(encoding="utf-8")
        assert "<license>TODO</license>\n  <license>Apache-2.0</license>" in xml
        assert "<depend>helper_pkg</depend>" in xml

    def test_without_transfers_package_xml_is_unchanged(self):
        assert "<license>" not in bg.render_package_xml("p", {"rclcpp"}).split("<license>TODO</license>")[1]


class TestWindow:
    @pytest.fixture
    def window(self, foreign):
        from ui.foreign_map_window import ForeignMapWindow
        QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        holder = {"target": None}
        window = ForeignMapWindow(str(foreign), target=lambda: holder["target"])
        window._tasks.wait_all(30000)
        QtWidgets.QApplication.processEvents()
        window.holder = holder
        yield window
        window.close()

    def test_button_needs_an_open_node(self, window):
        assert not window.btn_transfer.isEnabled()
        window._open_file("robo/src/thing.cpp")
        assert window.btn_transfer.isEnabled()

    def test_no_project_no_copy(self, window):
        window._open_file("robo/src/thing.cpp")
        window.transfer_node()
        assert "Studio" in window.lbl_summary.text()

    def test_nothing_is_copied_without_the_slider(self, window, studio, monkeypatch):
        from ui import foreign_map_window as fmw
        window.holder["target"] = (str(studio), ("cpp",))
        window._open_file("robo/src/thing.cpp")
        monkeypatch.setattr(fmw.TransferDialog, "exec", lambda self: QtWidgets.QDialog.Rejected)
        window.transfer_node()
        assert not (studio / "src" / "foreign").exists()

    def test_copy_after_the_slider(self, window, studio, monkeypatch):
        from ui import foreign_map_window as fmw
        window.holder["target"] = (str(studio), ("cpp",))
        window._open_file("robo/src/thing.cpp")
        monkeypatch.setattr(fmw.TransferDialog, "exec", lambda self: QtWidgets.QDialog.Accepted)
        moved = []
        window.transferred.connect(lambda project, payload: moved.append((project, payload)))
        window.transfer_node()
        assert len(moved) == 1 and moved[0][0] == str(studio)
        item = moved[0][1]["nodes"][0]
        assert item["entry"] == "foreign/robo/src/thing_node.cpp" and item["ros_name"] == "thing"
        assert item["ports"] == [{"mode": "pub", "name": "chatter", "topic": "/chatter",
                                  "type": "std_msgs::msg::String"}]
        assert moved[0][1]["group"] == ""
        assert (studio / "src" / "foreign" / "robo" / "src" / "thing_node.cpp").is_file()
        assert "Apache-2.0" in window.lbl_summary.text()

    def test_wrong_language_is_refused(self, window, studio):
        window.holder["target"] = (str(studio), ("python",))
        window._open_file("robo/src/thing.cpp")
        window.transfer_node()
        assert not (studio / "src" / "foreign").exists()

    def test_dialog_shows_the_license_warning(self, tmp_path):
        from ui.foreign_map_window import TransferDialog, _LEVEL_COLORS
        QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        write(tmp_path, "g/package.xml", package_xml("g", licenses=("GPL-3.0",)))
        write(tmp_path, "g/src/n.cpp", '#include "rclcpp/rclcpp.hpp"\nint main() { rclcpp::init(0, 0); '
              'auto n = rclcpp::Node::make_shared("n"); n->create_publisher<String>("t", 1); }\n')
        dialog = TransferDialog(plan_for(tmp_path, "n"))
        assert dialog.level == ct.DANGER
        assert "GPL-3.0" in dialog.lbl_license.text()
        assert _LEVEL_COLORS[ct.DANGER] in dialog.lbl_license.styleSheet()
        assert "src/n.cpp" in dialog.report.toPlainText()


# ---------- ports, several nodes, super node ----------

def duo(root):
    """Two programs of one package wired by a topic, as a map shows them."""
    write(root, "LICENSE", MIT_TEXT)
    write(root, "duo/package.xml", package_xml("duo", licenses=("MIT",), depends=("rclcpp", "std_msgs")))
    write(root, "duo/src/sender.cpp",
          '#include "rclcpp/rclcpp.hpp"\n#include "std_msgs/msg/string.hpp"\nint main(int c, char ** v) {\n'
          '  rclcpp::init(c, v);\n  auto n = rclcpp::Node::make_shared("sender");\n'
          '  auto p = n->create_publisher<std_msgs::msg::String>("/talk/words", 10);\n'
          '  auto s = n->create_service<Trigger>("reset", cb);\n}\n')
    write(root, "duo/src/receiver.cpp",
          '#include "rclcpp/rclcpp.hpp"\n#include "std_msgs/msg/string.hpp"\nint main(int c, char ** v) {\n'
          '  rclcpp::init(c, v);\n  auto n = rclcpp::Node::make_shared("receiver");\n'
          '  auto s = n->create_subscription<std_msgs::msg::String>("/talk/words", 10, cb);\n'
          '  auto c = n->create_subscription<std_msgs::msg::String>("/cmd", 10, cb);\n}\n')
    return root


class TestPorts:
    def test_ports_come_from_the_map(self, tmp_path):
        plan = plan_for(duo(tmp_path), "sender")
        assert plan.ports == [{"mode": "pub", "name": "words", "topic": "/talk/words",
                               "type": "std_msgs::msg::String"}]
        assert plan.other_interfaces == 1 and plan.ros_name == "sender"

    def test_the_shown_map_wins(self, tmp_path):
        """With a launch file or the live graph the window shows other names: those go to the canvas."""
        root = duo(tmp_path)
        fmap = fp.scan_project(str(root))
        shown = fp.ForeignMap(root=str(root), nodes=[
            fp.ForeignNode(n.id, n.name, n.package, n.language, n.file, n.executable, n.ros_name,
                           [fp.Endpoint(e.kind, "/remapped" if e.kind == fp.PUB else e.name, True, e.msg_type)
                            for e in n.endpoints], n.role, "/ns") for n in fmap.nodes])
        sender = next(n for n in fmap.nodes if n.name == "sender")
        assert ct.plan_transfer(fmap, sender.id, shown).ports[0]["topic"] == "/remapped"

    def test_unresolved_names_get_no_port(self):
        node = fp.ForeignNode("a.cpp", "a", "p", "cpp", "a.cpp", endpoints=[
            fp.Endpoint(fp.PUB, "name_from_param", False), fp.Endpoint(fp.SUB, "scan", True, "S")],
            namespace="/robot")
        ports, other = ct.canvas_ports(node)
        assert ports == [{"mode": "sub", "name": "scan", "topic": "/robot/scan", "type": "S"}] and other == 0

    def test_wires_between_moved_nodes(self):
        items = [{"ports": [{"mode": "pub", "name": "words", "topic": "/talk/words"}]},
                 {"ports": [{"mode": "sub", "name": "words", "topic": "/talk/words"},
                            {"mode": "sub", "name": "other", "topic": "/other"}]},
                 {"ports": [{"mode": "sub", "name": "words", "topic": "/elsewhere/words"}]}]
        assert ct.batch_wires(items) == [(0, "words", 1, "words")]


class TestSeveralNodes:
    @pytest.fixture
    def window(self, tmp_path):
        from ui.foreign_map_window import ForeignMapWindow
        QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        root = duo(tmp_path / "foreign")
        (tmp_path / "studio_proj" / "src" / "cpp").mkdir(parents=True)
        window = ForeignMapWindow(str(root), target=lambda: (str(tmp_path / "studio_proj"), ("cpp",)))
        window._tasks.wait_all(30000)
        QtWidgets.QApplication.processEvents()
        yield window
        window.close()

    def select_both(self, window):
        for file_id in ("duo/src/sender.cpp", "duo/src/receiver.cpp"):
            window._nodes[file_id].set_selected(True)
        window._update_transfer_button()

    def test_button_counts_the_selection(self, window):
        assert not window.btn_transfer.isEnabled()
        self.select_both(window)
        assert window.btn_transfer.isEnabled() and "2" in window.btn_transfer.text()

    def test_one_dialog_for_all_and_a_super_node(self, window, monkeypatch):
        from ui import foreign_map_window as fmw
        self.select_both(window)
        shown = []

        def accept(dialog):
            shown.append(dialog)
            dialog.chk_group.setChecked(True)
            return QtWidgets.QDialog.Accepted
        monkeypatch.setattr(fmw.TransferDialog, "exec", accept)
        moved = []
        window.transferred.connect(lambda project, payload: moved.append(payload))
        window.transfer_node()
        assert len(shown) == 1 and not shown[0].chk_group.isHidden()
        report = shown[0].report.toPlainText()
        assert "sender" in report and "receiver" in report
        assert shown[0].lbl_license.text().count("duo") == 1        # one package: its license once
        payload = moved[0]
        assert sorted(i["entry"] for i in payload["nodes"]) == ["foreign/duo/src/receiver.cpp",
                                                               "foreign/duo/src/sender.cpp"]
        assert payload["group"] == "duo"

    def test_one_node_has_no_super_node_choice(self, tmp_path):
        from ui.foreign_map_window import TransferDialog
        QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        dialog = TransferDialog([plan_for(duo(tmp_path), "sender")])
        assert dialog.chk_group.isHidden()


class TestStudioCanvas:
    """The main window turns the payload into nodes with ports, wires and a super node."""

    @pytest.fixture
    def win(self, tmp_path, request):
        import shutil
        from ui import main_window as mw
        QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        project = tmp_path / "proj"
        example = getattr(request, "param", "cpp_pubsub")
        shutil.copytree(os.path.join(root, "examples", example), project)
        w = mw.RosVisualRunner()
        w.on_load_project_init(str(project))
        w._logs = []
        w.system_log = w._logs.append
        w.project = project
        yield w
        w._mark_clean()
        w.close()

    def payload(self, w, tmp_path, group=""):
        foreign = duo(tmp_path / "foreign")
        items = []
        for x, name in ((0, "sender"), (300, "receiver")):
            plan = plan_for(foreign, name)
            result = ct.apply_transfer(str(w.project), plan)
            items.append({"entry": result.green[0], "language": "cpp", "ros_name": plan.ros_name,
                          "ports": plan.ports, "pos": [x, 50]})
        return {"nodes": items, "group": group}

    @staticmethod
    def bound(w, rel):
        return next(n for g in w.graphs.all() for n in g.all_nodes()
                    if n.has_property("bound_file") and n.get_property("bound_file") == rel)

    def test_ports_names_and_wires(self, win, tmp_path):
        win._on_code_transferred(str(win.project), self.payload(win, tmp_path))
        sender = self.bound(win, "foreign/duo/src/sender.cpp")
        receiver = self.bound(win, "foreign/duo/src/receiver.cpp")
        assert "words" in sender.outputs() and "words" in receiver.inputs()
        assert receiver.get_input("words") in sender.get_output("words").connected_ports()
        assert sender.get_property("node_name") == "sender" and sender.get_property("topic_name") == ""
        assert receiver.pos()[0] - sender.pos()[0] == 300

    def test_super_node(self, win, tmp_path):
        win._on_code_transferred(str(win.project), self.payload(win, tmp_path, group="duo"))
        sender = self.bound(win, "foreign/duo/src/sender.cpp")
        group = next(n for n in sender.graph.all_nodes()
                     if n.type_ in ("ros.nodes.RosGroup", "ros.nodes.RosGroupNode"))
        assert group.get_property("node_name") == "duo"
        assert sender.get_property("parent_group_id") == group.get_property("group_uid")
        # outside: what the group publishes, and what nothing inside feeds; 'words' is fed from inside
        assert list(group.outputs()) == ["Out_words"] and list(group.inputs()) == ["In_cmd"]
        receiver = self.bound(win, "foreign/duo/src/receiver.cpp")
        terminal = receiver.get_input("cmd").connected_ports()[0].node()
        assert terminal.type_ == "ros.nodes.internal.SubGraphInputNode" and not terminal.view.isVisible()

    def test_super_node_ports_survive_save_and_load(self, win, tmp_path):
        from ui import main_window as mw
        win._on_code_transferred(str(win.project), self.payload(win, tmp_path, group="duo"))
        ok, _ = win._save_now()
        assert ok
        again = mw.RosVisualRunner()
        try:
            again.on_load_project_init(str(win.project))
            group = next(n for g in again.graphs.all() for n in g.all_nodes()
                         if n.type_ in ("ros.nodes.RosGroup", "ros.nodes.RosGroupNode"))
            assert list(group.outputs()) == ["Out_words"] and list(group.inputs()) == ["In_cmd"]
            receiver = self.bound(again, "foreign/duo/src/receiver.cpp")
            assert "cmd" in receiver.inputs() and receiver.get_input("cmd").connected_ports()
            source = win.project / "src/foreign/duo/src/receiver.cpp"
            original = source.read_text(encoding="utf-8")
            assert receiver.get_property("code_content") == original
            assert again._save_now()[0]
            assert source.read_text(encoding="utf-8") == original
            launch = (win.project / "src/launch/project_launch.py").read_text(encoding="utf-8")
            assert "executable='receiver'" in launch and "executable='sender'" in launch
        finally:
            again._mark_clean()
            again.close()

    def test_another_project_is_left_alone(self, win, tmp_path):
        before = sum(len(g.all_nodes()) for g in win.graphs.all())
        win._on_code_transferred(str(tmp_path / "elsewhere"), {"nodes": [], "group": ""})
        assert sum(len(g.all_nodes()) for g in win.graphs.all()) == before

    @pytest.mark.parametrize("win", ["py_pubsub", "mixed_pubsub"], indirect=True)
    def test_imported_python_node_has_only_detected_ports(self, win, tmp_path):
        foreign = tmp_path / "foreign"
        write(foreign, "p/package.xml", package_xml("p"))
        write(foreign, "p/sender.py",
              "from rclpy.node import Node\nclass Sender(Node):\n"
              "    def __init__(self):\n        super().__init__('sender')\n"
              "        self.create_publisher(String, '/words', 10)\n")
        plan = plan_for(foreign, "sender")
        result = ct.apply_transfer(str(win.project), plan)
        rel = result.green[0]
        win._on_code_transferred(str(win.project), {"nodes": [
            {"entry": rel, "ports": plan.ports, "ros_name": plan.ros_name, "pos": [0, 0]},
        ]})
        assert list(self.bound(win, rel).outputs()) == ["words"]


def test_launch_keeps_the_ros_name_of_moved_code():
    from core.generators.launch_generator import LaunchCompiler
    code = LaunchCompiler([{"language": "cpp", "filename": "controller_server_node.cpp",
                            "relpath": "../foreign/nav2_controller/src/controller_server_node.cpp"},
                           {"language": "cpp", "filename": "mine.cpp"}], "pkg").compile()
    assert "name='controller_server_node'" not in code and "executable='controller_server_node'" in code
    assert "name='mine'" in code
