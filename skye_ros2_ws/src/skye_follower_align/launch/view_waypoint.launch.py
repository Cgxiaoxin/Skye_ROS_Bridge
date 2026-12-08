from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

_DEFAULT_SIGNS = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
_ORIN_RIGHT_SIGNS = [1.0, 1.0, 1.0, 1.0, 1.0, -1.0, -1.0]


def _launch_setup(context, *args, **kwargs):
    robot_profile = LaunchConfiguration("robot_profile").perform(
        context
    ).strip().lower()
    if robot_profile not in ("thor", "orin"):
        raise RuntimeError(
            f"robot_profile must be thor|orin (got: {robot_profile!r})"
        )
    left_signs = list(_DEFAULT_SIGNS)
    right_signs = (
        list(_ORIN_RIGHT_SIGNS)
        if robot_profile == "orin"
        else list(_DEFAULT_SIGNS)
    )
    waypoints_file = LaunchConfiguration("waypoints_file").perform(context).strip()
    params = {
        "use_sim_time": False,
        "robot_profile": robot_profile,
        "vel_ratio": 8,
        "acc_ratio": 8,
        "left_joint_signs": left_signs,
        "right_joint_signs": right_signs,
    }
    if waypoints_file:
        params["waypoints_file"] = waypoints_file

    return [
        Node(
            package="skye_follower_align",
            executable="view_waypoint_node",
            name="view_waypoint",
            output="screen",
            parameters=[params],
        ),
    ]


def generate_launch_description():
    default_yaml = PathJoinSubstitution(
        [FindPackageShare("skye_follower_align"), "config", "view_waypoints.yaml"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_profile", default_value="thor"),
            DeclareLaunchArgument("waypoints_file", default_value=default_yaml),
            OpaqueFunction(function=_launch_setup),
        ]
    )
