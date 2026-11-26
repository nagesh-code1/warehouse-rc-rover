"""Complete autonomous warehouse: simulation + navigation + manipulation + fleet management + dashboard.

Arguments
  gui:=true|false            Gazebo GUI (false = headless server)
  robots:=robot1,robot2,robot3
  use_camera:=true|false
  scheduler:=deadline_aware|nearest_idle
  orders_per_minute:=1.5
  dashboard:=true|false      start the web dashboard backend (http://localhost:3000)
  dashboard_port:=3000
  metrics_dir:=<path>
  actors:=true|false         simulated workers and forklift (actor_driver)
  demo:=true|false           hackathon demo: scripted orders and actor routes, see warehouse_bringup/demo_steps.py
  demo_low_battery_robot:=robot2    demo setting: this robot starts with a partly used battery ...
  demo_initial_battery:=32.0        ... of this many percent, so that charging happens within the demo
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from warehouse_common import layout as L


def _flag(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).strip().lower() in ("1", "true", "yes", "on")


def _has_executable(package: str, executable: str) -> bool:
    try:
        return os.path.isfile(os.path.join(get_package_prefix(package), "lib", package, executable))
    except PackageNotFoundError:
        return False


def _navigation_starts_tracker(nav_share: str) -> bool:
    """The tracker belongs to the navigation stack if navigation.launch.py already starts it: never run it twice."""
    with open(os.path.join(nav_share, "launch", "navigation.launch.py"), encoding="utf-8") as f:
        return "obstacle_tracker" in f.read()


def _setup(context):
    robots = [r for r in LaunchConfiguration("robots").perform(context).split(",") if r]
    sim_share = get_package_share_directory("warehouse_simulation")
    nav_share = get_package_share_directory("warehouse_navigation")
    demo = _flag(context, "demo")
    low_battery_robot = LaunchConfiguration("demo_low_battery_robot").perform(context)
    initial_battery = float(LaunchConfiguration("demo_initial_battery").perform(context))
    sim_time = {"use_sim_time": True}
    wall = {"use_sim_time": False}
    robots_csv = ",".join(robots)
    tf_remap = [("/tf", "tf"), ("/tf_static", "tf_static")]
    acts = []

    # 1. Gazebo + robots + bridges ------------------------------------------------------------------
    acts.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, "launch", "simulation.launch.py")),
        launch_arguments={"gui": LaunchConfiguration("gui"), "robots": robots_csv,
                          "use_camera": LaunchConfiguration("use_camera"),
                          "actors": LaunchConfiguration("actors"),      # simulation.launch.py starts actor_driver
                          "actor_demo": LaunchConfiguration("demo")}.items()))
    # 2. simulation services (wall clock so it survives a paused simulation)
    acts.append(Node(package="warehouse_simulation", executable="sim_manager", name="sim_manager", output="screen",
                     parameters=[wall, {"robots": robots_csv, "auto_start": False}]))
    # 3. fleet management ------------------------------------------------------------------------------
    acts.append(Node(package="warehouse_traffic_manager", executable="traffic_manager", name="traffic_manager",
                     output="screen", parameters=[sim_time]))
    # the demo director submits the first orders itself, so the demo starts from an empty order book
    order_params = ({"orders_per_minute": 0.0, "initial_orders": 0} if demo
                    else {"orders_per_minute": LaunchConfiguration("orders_per_minute")})
    acts.append(Node(package="warehouse_order_manager", executable="order_manager", name="order_manager",
                     output="screen", parameters=[sim_time, order_params]))
    acts.append(Node(package="warehouse_task_allocator", executable="task_allocator", name="task_allocator",
                     output="screen", parameters=[sim_time, {"scheduler": LaunchConfiguration("scheduler")}]))
    acts.append(Node(package="warehouse_metrics", executable="metrics_node", name="metrics_node", output="screen",
                     parameters=[sim_time, {"output_dir": LaunchConfiguration("metrics_dir")}]))
    # 4. Nav2 (after Gazebo had time to spawn the robots) ----------------------------------------------
    acts.append(TimerAction(period=12.0, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "navigation.launch.py")),
        launch_arguments={"robots": robots_csv}.items())]))
    # 5. per robot manipulation + state machine ----------------------------------------------------------
    for r in robots:
        agent_params = {"initial_battery_pct": initial_battery} if demo and r == low_battery_robot else {}
        acts.append(TimerAction(period=8.0, actions=[
            Node(package="warehouse_manipulation", executable="arm_controller", name="arm_controller",
                 namespace=r, output="screen", parameters=[sim_time], remappings=tf_remap),
            Node(package="warehouse_manipulation", executable="tag_detector", name="tag_detector",
                 namespace=r, output="screen", parameters=[sim_time]),
            Node(package="warehouse_robot_agent", executable="robot_agent", name="robot_agent", namespace=r,
                 output="screen", parameters=[sim_time, agent_params], remappings=tf_remap)]))
    # 5b. moving-obstacle perception (one tracker per robot, fed by that robot's own LiDAR) ------------------------
    if _navigation_starts_tracker(nav_share):
        pass
    elif _has_executable("warehouse_navigation", "obstacle_tracker"):
        for r in robots:
            acts.append(TimerAction(period=14.0, actions=[
                Node(package="warehouse_navigation", executable="obstacle_tracker", name="obstacle_tracker",
                     namespace=r, output="screen", parameters=[sim_time], remappings=tf_remap)]))
    else:
        acts.append(LogInfo(msg="WARNING: warehouse_navigation has no obstacle_tracker: moving obstacles are not tracked"))
    # 5c. hackathon demo ------------------------------------------------------------------------------------------
    if demo:
        acts.append(LogInfo(msg=f"DEMO SETTING: {low_battery_robot} starts at {initial_battery:.0f}% battery"))
        acts.append(Node(package="warehouse_bringup", executable="demo_director", name="demo_director",
                         output="screen",
                         parameters=[sim_time, {"robots": robots_csv, "low_battery_robot": low_battery_robot,
                                                "initial_battery_percent": initial_battery}]))
    # 6. start-up sequencer + dashboard backend -----------------------------------------------------------
    acts.append(Node(package="warehouse_bringup", executable="system_monitor", name="system_monitor",
                     output="screen", parameters=[wall, {"robots": robots_csv}]))
    acts.append(Node(package="warehouse_dashboard_bridge", executable="dashboard_bridge", name="dashboard_bridge",
                     output="screen", condition=IfCondition(LaunchConfiguration("dashboard")),
                     parameters=[wall, {"port": LaunchConfiguration("dashboard_port"),
                                        "robots": robots_csv}]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("robots", default_value=",".join(L.ROBOT_IDS)),
        DeclareLaunchArgument("use_camera", default_value="true"),
        DeclareLaunchArgument("scheduler", default_value="deadline_aware"),
        DeclareLaunchArgument("orders_per_minute", default_value="1.5"),
        DeclareLaunchArgument("dashboard", default_value="true"),
        DeclareLaunchArgument("dashboard_port", default_value="3000"),
        DeclareLaunchArgument("metrics_dir", default_value=os.path.join(os.path.expanduser("~"), "warehouse_metrics")),
        DeclareLaunchArgument("actors", default_value="true"),
        DeclareLaunchArgument("demo", default_value="false"),
        DeclareLaunchArgument("demo_low_battery_robot", default_value="robot2"),
        DeclareLaunchArgument("demo_initial_battery", default_value="32.0"),
        OpaqueFunction(function=_setup),
    ])
