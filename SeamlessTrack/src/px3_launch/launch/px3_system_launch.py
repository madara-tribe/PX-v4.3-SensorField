from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    color = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    # px2 only (構成A: px3 is embedded inside px2 process)
    arg_px2_pkg = DeclareLaunchArgument("px2_pkg", default_value="px2")
    arg_px2_exec = DeclareLaunchArgument("px2_exec", default_value="px2")

    # camera
    arg_camera = DeclareLaunchArgument("camera_path", default_value="/dev/video2")

    # watch-related params used by px2
    arg_watch_w = DeclareLaunchArgument("watch_width", default_value="320")
    arg_watch_h = DeclareLaunchArgument("watch_height", default_value="240")
    arg_watch_f = DeclareLaunchArgument("watch_fps", default_value="10.0")
    arg_active_w = DeclareLaunchArgument("active_width", default_value="1920")
    arg_active_h = DeclareLaunchArgument("active_height", default_value="1080")
    arg_active_f = DeclareLaunchArgument("active_fps", default_value="30.0")
    arg_diff_th = DeclareLaunchArgument("motion_diff_thresh", default_value="25")
    arg_ratio_th = DeclareLaunchArgument("motion_ratio_thresh", default_value="0.01")
    arg_min_fr = DeclareLaunchArgument("motion_min_frames", default_value="2")

    # px2 params
    arg_lost = DeclareLaunchArgument("lost_max_frames", default_value="15")
    arg_save = DeclareLaunchArgument("save_frames", default_value="false")
    arg_prepro_use = DeclareLaunchArgument("preprocess_enable", default_value="true")

    arg_xmax = DeclareLaunchArgument("xmax", default_value="350.0")
    arg_xmin = DeclareLaunchArgument("xmin", default_value="0.0")
    arg_ymax = DeclareLaunchArgument("ymax", default_value="90.0")
    arg_ymin = DeclareLaunchArgument("ymin", default_value="20.0")

    arg_x_center_deg = DeclareLaunchArgument("x_center_deg", default_value="90.0")
    arg_y_center_deg = DeclareLaunchArgument("y_center_deg", default_value="90.0")
    # embedded px3 params (passed to px2 executable)
    arg_serial = DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0")
    arg_baudrate = DeclareLaunchArgument("baudrate", default_value="115200")

     # PD controller gains and step limit
    arg_max_step = DeclareLaunchArgument("max_step_deg", default_value="3.0")
    arg_kp_yaw   = DeclareLaunchArgument("kp_yaw",       default_value="0.3")
    arg_kd_yaw   = DeclareLaunchArgument("kd_yaw",       default_value="0.2")
    arg_kp_pitch = DeclareLaunchArgument("kp_pitch",     default_value="0.3")
    arg_kd_pitch = DeclareLaunchArgument("kd_pitch",     default_value="0.2")

    px2_node = Node(
        package=LaunchConfiguration("px2_pkg"),
        executable=LaunchConfiguration("px2_exec"),
        name="px2",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "device_path": LaunchConfiguration("camera_path"),
                "lost_max_frames": ParameterValue(
                    LaunchConfiguration("lost_max_frames"), value_type=int
                ),
                "save_frames": ParameterValue(LaunchConfiguration("save_frames"), value_type=bool),
                "preprocess_enable": ParameterValue(
                    LaunchConfiguration("preprocess_enable"), value_type=bool
                ),
                "xmax": ParameterValue(LaunchConfiguration("xmax"), value_type=float),
                "xmin": ParameterValue(LaunchConfiguration("xmin"), value_type=float),
                "ymax": ParameterValue(LaunchConfiguration("ymax"), value_type=float),
                "ymin": ParameterValue(LaunchConfiguration("ymin"), value_type=float),
                "x_center_deg": ParameterValue(
                    LaunchConfiguration("x_center_deg"), value_type=float
                ),
                "y_center_deg": ParameterValue(
                    LaunchConfiguration("y_center_deg"), value_type=float
                ),
                "max_step_deg": ParameterValue(LaunchConfiguration("max_step_deg"), value_type=float),
                "kp_yaw":       ParameterValue(LaunchConfiguration("kp_yaw"),       value_type=float),
                "kd_yaw":       ParameterValue(LaunchConfiguration("kd_yaw"),       value_type=float),
                "kp_pitch":     ParameterValue(LaunchConfiguration("kp_pitch"),     value_type=float),
                "kd_pitch":     ParameterValue(LaunchConfiguration("kd_pitch"),     value_type=float),
                "serial_port": LaunchConfiguration("serial_port"),
                "baudrate": ParameterValue(LaunchConfiguration("baudrate"), value_type=int),
                "watch_width": ParameterValue(LaunchConfiguration("watch_width"), value_type=int),
                "watch_height": ParameterValue(LaunchConfiguration("watch_height"), value_type=int),
                "watch_fps": ParameterValue(LaunchConfiguration("watch_fps"), value_type=float),
                "active_width": ParameterValue(LaunchConfiguration("active_width"), value_type=int),
                "active_height": ParameterValue(
                    LaunchConfiguration("active_height"), value_type=int
                ),
                "active_fps": ParameterValue(LaunchConfiguration("active_fps"), value_type=float),
                "motion_diff_thresh": ParameterValue(
                    LaunchConfiguration("motion_diff_thresh"), value_type=int
                ),
                "motion_ratio_thresh": ParameterValue(
                    LaunchConfiguration("motion_ratio_thresh"), value_type=float
                ),
                "motion_min_frames": ParameterValue(
                    LaunchConfiguration("motion_min_frames"), value_type=int
                ),
            }
        ],
    )

    return LaunchDescription(
        [
            color,
            arg_px2_pkg,
            arg_px2_exec,
            arg_camera,
            arg_watch_w,
            arg_watch_h,
            arg_watch_f,
            arg_active_w,
            arg_active_h,
            arg_active_f,
            arg_diff_th,
            arg_ratio_th,
            arg_min_fr,
            arg_lost,
            arg_save,
            arg_prepro_use,
            arg_xmax,
            arg_xmin,
            arg_ymax,
            arg_ymin,
            arg_x_center_deg,
            arg_y_center_deg,
            arg_max_step,
            arg_kp_yaw,
            arg_kd_yaw,
            arg_kp_pitch,
            arg_kd_pitch,
            arg_serial,
            arg_baudrate,
            px2_node,
        ]
    )
