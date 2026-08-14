from pathlib import Path

import xml.etree.ElementTree as ET
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
DESCRIPTION_ROOT = PACKAGE_ROOT.parent / "aubo_description"


def test_ros2_control_macro_declares_rtde_rate():
    macro_path = DESCRIPTION_ROOT / "urdf/xacro/inc/aubo.ros2_control.xacro"
    root = ET.parse(macro_path).getroot()
    namespace = "{http://www.ros.org/wiki/xacro}"
    macro = root.find(f"{namespace}macro")

    assert "rtde_state_rate:=200" in macro.attrib["params"]
    rate_parameter = next(
        parameter
        for parameter in root.iter("param")
        if parameter.attrib.get("name") == "rtde_state_rate"
    )
    assert rate_parameter.text == "${rtde_state_rate}"


def test_top_level_xacro_forwards_rtde_rate():
    source = (
        DESCRIPTION_ROOT / "urdf/xacro/inc/aubo_ros2.xacro"
    ).read_text(encoding="utf-8")

    assert '<xacro:arg name="rtde_state_rate" default="200"/>' in source
    assert 'rtde_state_rate="${rtde_state_rate}"' in source


def test_launch_declares_and_forwards_rtde_rate():
    launch_source = (
        PACKAGE_ROOT / "launch/aubo_control.launch.py"
    ).read_text(encoding="utf-8")

    assert '"rtde_state_rate"' in launch_source
    assert '"rtde_state_rate:="' in launch_source


def test_hardware_controller_profiles_have_finite_goal_constraints():
    expected_joints = {
        "shoulder_joint",
        "upperArm_joint",
        "foreArm_joint",
        "wrist1_joint",
        "wrist2_joint",
        "wrist3_joint",
    }
    for name in ("aubo_controllers_125hz.yaml", "aubo_controllers.yaml"):
        data = yaml.safe_load((PACKAGE_ROOT / "config" / name).read_text())
        constraints = data["joint_trajectory_controller"]["ros__parameters"][
            "constraints"
        ]
        assert constraints["stopped_velocity_tolerance"] > 0.0, name
        assert constraints["goal_time"] > 0.0, name
        assert expected_joints.issubset(constraints), name
        for joint in expected_joints:
            assert constraints[joint]["trajectory"] > 0.0, (name, joint)
            assert constraints[joint]["goal"] > 0.0, (name, joint)
