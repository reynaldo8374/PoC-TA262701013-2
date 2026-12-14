from math import radians
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("visual", default_value="stik", choices=["stik", "clamp", "lengkap"]),
        DeclareLaunchArgument("mode", default_value="dinamika",
                              choices=["dinamika", "kinematika", "computed_torque", "visualisasi"]),
        DeclareLaunchArgument("plot", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=launch_simulation),
    ])


def robot_description(folder, visual):
    path = folder / "avs_stik.urdf"
    if visual == "stik":
        return path.read_text(encoding="utf-8")

    robot = ET.parse(path).getroot()
    if visual == "lengkap":
        for link in robot.findall("link"):
            for shape in link.findall("visual"):
                if shape.get("name") != "positive_axis":
                    link.remove(shape)
        for name in ("base_link", "link_1", "link_2", "link_3", "link_4", "link_5"):
            link = robot.find(f"./link[@name='{name}']")
            mesh_path = folder / "meshes" / "robot" / f"{name}.stl"
            add_mesh(link, name, mesh_path, "0 0 0", "0 0 0")
        return ET.tostring(robot, encoding="unicode")

    wrist = robot.find("./link[@name='link_5']")
    tip = robot.find("./link[@name='pivot_6']")
    wrist.remove(wrist.find("./visual[@name='axial_link_6']"))
    tip.remove(tip.find("./visual[@name='tip']"))

    # The CAD J5 axis passes through z=66 mm along mesh +X.
    # Align it with the wrist's -Y axis and keep the tool along wrist +Z.
    add_mesh(wrist, "clamp_cad", folder / "meshes" / "clamp.stl",
             "0 0 -0.066", "0 0 -1.5707963267948966")
    return ET.tostring(robot, encoding="unicode")


def add_mesh(link, name, mesh_path, xyz, rpy):
    if not mesh_path.is_file():
        raise FileNotFoundError(f"Mesh {name} belum tersedia: {mesh_path}")

    mesh_visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(mesh_visual, "origin", xyz=xyz, rpy=rpy)
    geometry = ET.SubElement(mesh_visual, "geometry")
    ET.SubElement(geometry, "mesh", filename=mesh_path.as_uri())
    material = ET.SubElement(mesh_visual, "material", name=f"{name}_metal")
    ET.SubElement(material, "color", rgba="0.70 0.75 0.80 1")


def launch_simulation(context):
    folder = Path(__file__).resolve().parent
    description = robot_description(folder, LaunchConfiguration("visual").perform(context))
    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{
                "robot_description": ParameterValue(description, value_type=str),
                "publish_frequency": 50.0,
            }],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(folder / "avs_stik.rviz")],
            output="screen",
        ),
    ]
    mode = LaunchConfiguration("mode").perform(context)
    if mode == "dinamika":
        processes = [
            ExecuteProcess(cmd=[sys.executable, "-u", str(folder / script)], output="screen")
            for script in ("simulate_live.py", "panel_torsi.py")
        ]
        if LaunchConfiguration("plot").perform(context) == "true":
            # PlotJuggler resolves layout curves against the active stream.
            nodes.append(ExecuteProcess(
                cmd=["ros2", "run", "plotjuggler", "plotjuggler"],
                cwd=str(folder),
                output="screen",
            ))
        # Give the torque panel time to open before launching RViz in WSLg.
        processes.append(TimerAction(period=3.0, actions=nodes))
        return processes

    if mode == "kinematika":
        # Start from the same pose as the dynamics simulation.
        nodes.append(Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            parameters=[{"zeros.J2": radians(30), "zeros.J3": radians(-30)}],
            output="screen",
        ))
    elif mode == "computed_torque":
        nodes.append(ExecuteProcess(
            cmd=[sys.executable, "-u", str(folder / "panel_ctc.py")],
            output="screen",
        ))
    return nodes
