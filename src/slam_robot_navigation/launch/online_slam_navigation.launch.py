import math
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml
import yaml


# Nav2 uses `footprint` and ignores `robot_radius` whenever the polygon is not
# empty, so the 0.22 m radius left in the official parameters is inert.
ROBOT_FOOTPRINT = (
    "[[0.155, 0.160], [0.075, 0.188], [-0.075, 0.188], "
    "[-0.295, 0.160], [-0.295, -0.160], [-0.075, -0.188], "
    "[0.075, -0.188], [0.155, -0.160]]"
)

# The 3D robot is 0.35 m high including the LiDAR housing. The extra 0.10 m
# accounts for attitude, suspension-free simulation motion, and modelling
# tolerance. RTAB-Map projects the same band into /rtabmap/map, so the static
# contract test keeps this value in step with rtabmap_3d.yaml.
MIN_OBSTACLE_HEIGHT = "0.05"
MAX_OBSTACLE_HEIGHT = "0.45"

# The local costmap uses a voxel layer, whose vertical extent is
# origin_z + z_voxels * z_resolution. nav2_voxel_grid supports at most 16 z
# values; fifteen 0.03 m voxels exactly cover the swept-height band.
VOXEL_ORIGIN_Z = "0.0"
VOXEL_RESOLUTION_Z = "0.03"
VOXEL_COUNT_Z = "15"


def guard_navigation_tree(params_file, directory):
    """Wrap the selected Nav2 tree without copying its planning and recovery policy."""
    params = yaml.safe_load(Path(params_file).read_text())
    bt = params["bt_navigator"]["ros__parameters"]
    plugins = bt.setdefault("plugin_lib_names", [])
    plugin = "slam_wait_for_localization_bt_node"
    if plugin not in plugins:
        plugins.append(plugin)
    key = "default_nav_to_pose_bt_xml"
    source = bt.get(key) or (
        get_package_share_path("nav2_bt_navigator") / "behavior_trees"
        / "navigate_to_pose_w_replanning_and_recovery.xml"
    )
    xml = ET.parse(source)
    root = xml.getroot()
    tree = root.find(f"BehaviorTree[@ID='{root.get('main_tree_to_execute', 'MainTree')}']")
    if tree is None or len(tree) != 1:
        raise RuntimeError(f"Expected a single Nav2 tree root in {source}")
    child = tree[0]
    tree.remove(child)
    ET.SubElement(tree, "WaitForLocalization", timeout="15.0").append(child)
    bt[key] = str(directory / "guarded_navigate_to_pose.xml")
    xml.write(bt[key])
    output = directory / "navigation.yaml"
    output.write_text(yaml.safe_dump(params))
    return str(output)


def launch_navigation(context):
    navigation_launch = PathJoinSubstitution(
        [FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"]
    )
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    params_file = LaunchConfiguration("params_file")
    rviz_config = LaunchConfiguration("rviz_config")
    map_topic = LaunchConfiguration("map_topic")
    lidar_topic = LaunchConfiguration("lidar_topic")
    forward_speed = LaunchConfiguration("max_forward_speed").perform(context)
    regulated_pursuit = IfCondition(LaunchConfiguration("regulated_pursuit")).evaluate(context)
    responsive_replanning = IfCondition(LaunchConfiguration("responsive_replanning"))
    response_params = {}
    guarded = IfCondition(LaunchConfiguration("localization_guard")).evaluate(context)
    if guarded:
        response_params["collision_monitor.ros__parameters.cmd_vel_out_topic"] = (
            "/custom_slam_3d/navigation_cmd_vel"
        )
    if forward_speed:
        speed = float(forward_speed)
        if not math.isfinite(speed) or speed <= 0.0:
            raise ValueError("max_forward_speed must be finite and positive")
        speed_key = "desired_linear_vel" if regulated_pursuit else "vx_max"
        response_params[f"controller_server.ros__parameters.FollowPath.{speed_key}"] = str(speed)
    if regulated_pursuit:
        response_params.update({
            "controller_server.ros__parameters.FollowPath.plugin":
                "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
            "controller_server.ros__parameters.FollowPath.use_collision_detection": "true",
            "controller_server.ros__parameters.FollowPath.lookahead_dist": "0.45",
        })
    else:
        # Keep MPPI collision scoring consistent with the asymmetric footprint.
        response_params[
            "controller_server.ros__parameters.FollowPath.CostCritic.consider_footprint"
        ] = "true"
    if responsive_replanning.evaluate(context):
        response_params.update({
            "global_costmap.global_costmap.ros__parameters.update_frequency": "4.0",
            "bt_navigator.ros__parameters.default_nav_to_pose_bt_xml": PathJoinSubstitution([
                FindPackageShare("slam_robot_navigation"), "config",
                "navigate_to_pose_fast_replanning.xml",
            ]),
        })

    # Adapt Jazzy's defaults for the online SLAM frames and interfaces.
    # The motion-response profile is opt-in for users of this shared launch.
    # Map Server and AMCL are absent: online SLAM already owns map -> odom.
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            "bt_navigator.ros__parameters.robot_base_frame": "base_footprint",
            "behavior_server.ros__parameters.robot_base_frame": "base_footprint",
            "docking_server.ros__parameters.base_frame": "base_footprint",
            "local_costmap.local_costmap.ros__parameters.robot_base_frame":
                "base_footprint",
            "local_costmap.local_costmap.ros__parameters.footprint":
                ROBOT_FOOTPRINT,
            "global_costmap.global_costmap.ros__parameters.robot_base_frame":
                "base_footprint",
            "global_costmap.global_costmap.ros__parameters.footprint":
                ROBOT_FOOTPRINT,
            **response_params,
            "global_costmap.global_costmap.ros__parameters.static_layer.map_topic":
                map_topic,
            "global_costmap.global_costmap.ros__parameters."
            "static_layer.subscribe_to_updates": "false",
            "local_costmap.local_costmap.ros__parameters.voxel_layer.scan.topic":
                lidar_topic,
            "local_costmap.local_costmap.ros__parameters."
            "voxel_layer.scan.data_type": "PointCloud2",
            "local_costmap.local_costmap.ros__parameters."
            "voxel_layer.scan.min_obstacle_height": MIN_OBSTACLE_HEIGHT,
            "local_costmap.local_costmap.ros__parameters."
            "voxel_layer.scan.max_obstacle_height": MAX_OBSTACLE_HEIGHT,
            "local_costmap.local_costmap.ros__parameters."
            "voxel_layer.origin_z": VOXEL_ORIGIN_Z,
            "local_costmap.local_costmap.ros__parameters."
            "voxel_layer.z_resolution": VOXEL_RESOLUTION_Z,
            "local_costmap.local_costmap.ros__parameters."
            "voxel_layer.z_voxels": VOXEL_COUNT_Z,
            # Layer-level ceiling also bounds raytrace clearing, so returns
            # above the navigation band neither mark nor clear.
            "local_costmap.local_costmap.ros__parameters."
            "voxel_layer.max_obstacle_height": MAX_OBSTACLE_HEIGHT,
            "global_costmap.global_costmap.ros__parameters."
            "obstacle_layer.scan.topic": lidar_topic,
            "global_costmap.global_costmap.ros__parameters."
            "obstacle_layer.scan.data_type": "PointCloud2",
            "global_costmap.global_costmap.ros__parameters."
            "obstacle_layer.scan.min_obstacle_height": MIN_OBSTACLE_HEIGHT,
            "global_costmap.global_costmap.ros__parameters."
            "obstacle_layer.scan.max_obstacle_height": MAX_OBSTACLE_HEIGHT,
            "collision_monitor.ros__parameters.scan.type": "pointcloud",
            "collision_monitor.ros__parameters.scan.topic": lidar_topic,
            "collision_monitor.ros__parameters.scan.min_height":
                MIN_OBSTACLE_HEIGHT,
            "collision_monitor.ros__parameters.scan.max_height":
                MAX_OBSTACLE_HEIGHT,
        },
        convert_types=True,
    )

    actions = []
    if guarded:
        library_dir = Path(get_package_prefix("slam_robot_navigation")) / "lib"
        if not (library_dir / "libslam_wait_for_localization_bt_node.so").is_file():
            raise RuntimeError("Missing localization BT plugin; rebuild slam_robot_navigation")
        actions.append(AppendEnvironmentVariable(
            "LD_LIBRARY_PATH", str(library_dir), prepend=True))
        # RewrittenYaml only converts scalar parameters, not plugin_lib_names (a list).
        temporary = tempfile.TemporaryDirectory(prefix="slam_nav2_")
        configured_params = guard_navigation_tree(
            configured_params.perform(context), Path(temporary.name))
        actions.append(RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup())])))

    return actions + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(navigation_launch),
            launch_arguments={
                "namespace": "",
                "use_sim_time": use_sim_time,
                "params_file": configured_params,
                "autostart": autostart,
                "use_composition": use_composition,
                "use_respawn": "false",
            }.items(),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rtabmap_navigation_rviz",
            output="screen",
            condition=IfCondition(use_rviz),
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": use_sim_time}],
            remappings=[("/map", map_topic)],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("use_composition", default_value="False"),
        DeclareLaunchArgument("params_file", default_value=PathJoinSubstitution(
            [FindPackageShare("nav2_bringup"), "params", "nav2_params.yaml"]
        )),
        DeclareLaunchArgument("rviz_config", default_value=PathJoinSubstitution(
            [FindPackageShare("nav2_bringup"), "rviz", "nav2_default_view.rviz"]
        )),
        DeclareLaunchArgument("map_topic", default_value="/rtabmap/map"),
        DeclareLaunchArgument("lidar_topic", default_value="/lidar_3d/points"),
        DeclareLaunchArgument(
            "max_forward_speed", default_value="",
            description="Override the MPPI forward speed cap (m/s); empty keeps params_file.",
        ),
        DeclareLaunchArgument("responsive_replanning", default_value="false"),
        DeclareLaunchArgument("regulated_pursuit", default_value="false"),
        DeclareLaunchArgument("localization_guard", default_value="false"),
        OpaqueFunction(function=launch_navigation),
    ])
