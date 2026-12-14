"""Plan a site with CBS (or prioritized planning) and watch it in RViz.

  ros2 launch cfp_ros demo.launch.py
  ros2 launch cfp_ros demo.launch.py site:=construction_site_32.txt algorithm:=prioritized
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("cfp_ros")
    site = LaunchConfiguration("site")
    return LaunchDescription([
        DeclareLaunchArgument("site", default_value="site_doorway.txt",
                              description="Site file name in the package's maps folder"),
        DeclareLaunchArgument("algorithm", default_value="cbs", description="cbs or prioritized"),
        DeclareLaunchArgument("step_period_s", default_value="0.5", description="Seconds per plan time step"),
        DeclareLaunchArgument("rviz", default_value="true", description="Start RViz"),
        Node(package="cfp_ros", executable="planner_node", name="planner", output="screen",
             parameters=[{
                 "site_file": PathJoinSubstitution([share, "maps", site]),
                 "algorithm": LaunchConfiguration("algorithm"),
             }]),
        Node(package="cfp_ros", executable="fleet_sim_node", name="fleet_sim", output="screen",
             parameters=[{"step_period_s": LaunchConfiguration("step_period_s")}]),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", PathJoinSubstitution([share, "rviz", "demo.rviz"])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
