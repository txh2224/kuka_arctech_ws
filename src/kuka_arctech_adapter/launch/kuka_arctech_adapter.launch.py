from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Optional ROS namespace for multi-robot deployment (e.g., 'robot1').",
    )
    node_name_arg = DeclareLaunchArgument(
        "node_name",
        default_value="kuka_arctech_adapter",
        description="Name of the KUKA ArcTech adapter node.",
    )
    log_level_arg = DeclareLaunchArgument(
        "log_level",
        default_value="info",
        description="ROS 2 logging level (debug, info, warn, error, fatal).",
    )
    transport_mode_arg = DeclareLaunchArgument(
        "transport_mode",
        default_value="mock",
        description="KRC transport mode ('mock' or 'manual'; 'verified' planned).",
    )
    manual_export_dir_arg = DeclareLaunchArgument(
        "manual_export_dir",
        default_value="output",
        description="Output directory for generated .src/.dat/manifest when transport_mode:=manual.",
    )
    status_period_ms_arg = DeclareLaunchArgument(
        "status_period_ms",
        default_value="200",
        description="BackendStatus broadcast period in milliseconds (default 200ms / 5 Hz).",
    )
    idle_prompt_period_ms_arg = DeclareLaunchArgument(
        "idle_prompt_period_ms",
        default_value="500",
        description="Single-line terminal idle waiting prompt period in milliseconds (<=0 disables).",
    )
    templates_dir_arg = DeclareLaunchArgument(
        "templates_dir",
        default_value="",
        description="Optional override directory for KRL golden templates (empty uses installed share/templates).",
    )
    validator_config_path_arg = DeclareLaunchArgument(
        "validator_config_path",
        default_value="",
        description="Optional override path for validator.json (empty uses installed share/config/validator.json).",
    )
    mapper_config_path_arg = DeclareLaunchArgument(
        "mapper_config_path",
        default_value="",
        description="Optional override path for mapper.json (empty uses installed share/config/mapper.json).",
    )
    recipes_config_path_arg = DeclareLaunchArgument(
        "recipes_config_path",
        default_value="",
        description="Optional override path for weld_recipes.json (empty uses installed share/config/weld_recipes.json).",
    )
    debug_dir_arg = DeclareLaunchArgument(
        "debug_dir",
        default_value="debug",
        description="Directory for Action, Stop service and status debug records. Empty disables recording.",
    )

    adapter_node = Node(
        package="kuka_arctech_adapter",
        executable="adapter_node",
        namespace=LaunchConfiguration("namespace"),
        name=LaunchConfiguration("node_name"),
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "transport_mode": ParameterValue(LaunchConfiguration("transport_mode"), value_type=str),
                "manual_export_dir": ParameterValue(LaunchConfiguration("manual_export_dir"), value_type=str),
                "status_period_ms": ParameterValue(LaunchConfiguration("status_period_ms"), value_type=int),
                "idle_prompt_period_ms": ParameterValue(LaunchConfiguration("idle_prompt_period_ms"), value_type=int),
                "templates_dir": ParameterValue(LaunchConfiguration("templates_dir"), value_type=str),
                "validator_config_path": ParameterValue(LaunchConfiguration("validator_config_path"), value_type=str),
                "mapper_config_path": ParameterValue(LaunchConfiguration("mapper_config_path"), value_type=str),
                "recipes_config_path": ParameterValue(LaunchConfiguration("recipes_config_path"), value_type=str),
                "debug_dir": ParameterValue(LaunchConfiguration("debug_dir"), value_type=str),
            }
        ],
        arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
    )

    return LaunchDescription(
        [
            namespace_arg,
            node_name_arg,
            log_level_arg,
            transport_mode_arg,
            manual_export_dir_arg,
            status_period_ms_arg,
            idle_prompt_period_ms_arg,
            templates_dir_arg,
            validator_config_path_arg,
            mapper_config_path_arg,
            recipes_config_path_arg,
            debug_dir_arg,
            adapter_node,
        ]
    )
