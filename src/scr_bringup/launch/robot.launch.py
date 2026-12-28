"""[Pi] 실물 로봇 켜기: 로봇 모델(TF) + 내 브리지 + 라이다. 이 위에 SLAM·Nav2 를 시뮬처럼 얹는다.

  ros2 launch scr_bringup robot.launch.py ugv_port:=/dev/ttyXXX
  ros2 launch scr_bringup robot.launch.py ugv_port:=/dev/ttyXXX use_lidar:=false   # 바퀴만 시험
  ros2 launch scr_bringup robot.launch.py ugv_port:=/dev/ttyXXX odom_source:=lidar  # 12-20 라이다 odom (lidar_odom.py)

  켜지는 것                    내는 것
  robot_state_publisher       TF base_footprint → base_link → laser  (scr_description 의 URDF)
  ugv02_bridge (내 코드)       /odom, TF odom → base_footprint, /battery_state  ← /cmd_vel
  rplidar (RPLIDAR C1)         /scan_raw (frame: laser)
  laser_filters (활용)          /scan = /scan_raw 에서 "로봇 뒤쪽 절반 상자" 안의 점을 버림 (11-17)
                               실측 (tools/bench/lidar_occlusion.py): 팬틸트 고정대가 뒤쪽 +160~−157° 를 2~4 cm 로,
                               서보선이 고개 돌릴 때 옆 뒤(−108~−149°, +142~+156°)를 3~17 cm 로 가림 — 전부 뒤쪽 절반.
                               상자 base_link x −0.16~+0.078 (= LiDAR 기준 뒤 0~24 cm; LiDAR 는 차체 중심 앞 7.8 cm,
                               11-18 실측), y ±0.18 m. 차체 뒤 끝 −0.126 + 여유. 앞쪽은 그대로
                               (거리 18 cm 로 다 자르면 앞 범퍼 앞 5 cm 가 안 보임 → 기각). scan_filter:=false 면 예전처럼

ugv_port 는 일부러 기본값이 없다: UGV02 가 USB 로 붙는지(/dev/ttyUSB* 또는 /dev/ttyACM*) GPIO UART(/dev/ttyAMA0) 로
붙는지 도착 날 확인해서 직접 넣는다 (docs/ugv02-protocol.md day-1). 라이다와 UGV02 가 둘 다 USB 면 이름이
꽂는 순서에 따라 바뀔 수 있음 → 나중에 udev 규칙으로 고정 이름(/dev/ugv02, /dev/lidar) 부여.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory("scr_description"), "urdf", "ugv02.urdf.xacro")
    description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)
    ugv_port = LaunchConfiguration("ugv_port")
    lidar_port = LaunchConfiguration("lidar_port")
    track_width = LaunchConfiguration("track_width")

    return LaunchDescription([
        DeclareLaunchArgument("ugv_port", description="UGV02(ESP32) 시리얼 포트 — 도착 날 확인"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/ttyUSB0", description="RPLIDAR C1 포트"),
        DeclareLaunchArgument("use_lidar", default_value="true"),
        DeclareLaunchArgument("scan_filter", default_value="true",
                              description="true = /scan_raw → laser_filters (scan_min 안쪽 버림) → /scan"),
        DeclareLaunchArgument("track_width", default_value="0.170",
                              description="/cmd_vel 을 좌우 바퀴 속도로 나눌 때 쓰는 바퀴 간격 [m] (실측)"),
        DeclareLaunchArgument("drive_mode", default_value="pwm",
                              description="pwm = 저속용 우리 제어(T:11, v5, 힘 제한·/motor_out — Whisker 필수) / pid = 펌웨어 속도 제어(T:1). "
                                          "11-08: 기본이 pid 라 Whisker 시험이 명령을 못 보고 힘 제한도 꺼졌었음 → pwm"),

        # 11-19: 팬틸트 달고 무거워져 회전이 힘 제한 55 에 붙음 (crawl_test: 제자리·호 PWM 55 천장, gyro 못 따라감) → 재보려고 밖으로 뺌
        DeclareLaunchArgument("push_cap_straight", default_value="40.0", description="브리지 v8.1 힘 제한: 직진 PWM 상한"),
        DeclareLaunchArgument("push_cap_turn", default_value="75.0", description="브리지 v8.1 힘 제한: 회전 PWM 상한. "
                              "11-19 crawl_test (팬틸트 무게): 호 (0.06, ±0.3) 왼쪽 ~60 / 오른쪽 65~70 필요, 55 면 오른쪽 안 돎. 소리 차이 없음. "
                              "브리지는 '회전 마찰' 과 '막힘' 을 구별 못 함 (둘 다 바퀴 안 돎) → 회전은 너그럽게 75, 안전은 직진 40 이 맡음"),

        # 12-20: 저속 스키드 곡선에서 자이로가 90° 마다 ~5° 틀림 (정답 지도 대비) → 라이다로 odom.
        #   lidar = 브리지는 /wheel_odom 만 (TF 안 냄) + nodes/navigation/lidar_odom.py 가 /odom·TF. wheel = 예전 그대로
        DeclareLaunchArgument("odom_source", default_value="wheel", description="wheel | lidar (12-20 라이다 odom)"),
        # 12-28 스캔 펴는 곳 (하나뿐): /scan → /scan_deskew (lidar_odom·SLAM), /scan_still (world_model·floor_hazard).
        #   nav.launch 에서 옮김 — lidar_odom 도 편 스캔을 받으므로 라이다와 늘 같이 켜져야 함
        ExecuteProcess(cmd=["python3", "-u", os.path.expanduser("~/semantic-companion-robot/nodes/navigation/scan_gate.py")], output="screen"),
        ExecuteProcess(cmd=["python3", "-u", os.path.expanduser("~/semantic-companion-robot/nodes/navigation/lidar_odom.py")],
                       output="screen",
                       condition=IfCondition(PythonExpression(["'", LaunchConfiguration("odom_source"), "' == 'lidar'"]))),

        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}]),

        Node(package="scr_ugv02", executable="ugv02_bridge", output="screen",
             parameters=[{"port": ugv_port, "baud": 115200, "track_width": track_width,
                          "drive_mode": LaunchConfiguration("drive_mode"),
                          "push_cap_straight": ParameterValue(LaunchConfiguration("push_cap_straight"), value_type=float),
                          "push_cap_turn": ParameterValue(LaunchConfiguration("push_cap_turn"), value_type=float),
                          "odom_topic": PythonExpression(["'wheel_odom' if '", LaunchConfiguration("odom_source"),
                                                          "' == 'lidar' else 'odom'"]),
                          "publish_tf": ParameterValue(PythonExpression(["'", LaunchConfiguration("odom_source"),
                                                                         "' != 'lidar'"]), value_type=bool)}]),

        # RPLIDAR C1: Slamtec sllidar_ros2 (src/sllidar_ros2 submodule). 10-28 실측: Standard, 5 kHz, 10.0 Hz, 720 beams.
        #   apt rplidar_ros 2.1.0 (SDK 1.12) 는 C1 에서 "Cannot start scan: 80008002" → 사용 안 함
        Node(package="sllidar_ros2", executable="sllidar_node", output="screen",
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration("use_lidar"), "' == 'true' and '",
                                                     LaunchConfiguration("scan_filter"), "' == 'true'"])),
             parameters=[{"channel_type": "serial", "serial_port": lidar_port, "serial_baudrate": 460800,
                          "frame_id": "laser", "inverted": False, "angle_compensate": True, "scan_mode": "Standard"}],
             remappings=[("scan", "scan_raw")]),
        Node(package="sllidar_ros2", executable="sllidar_node", output="screen",       # 거르기 끔: 예전처럼 바로 /scan
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration("use_lidar"), "' == 'true' and '",
                                                     LaunchConfiguration("scan_filter"), "' != 'true'"])),
             parameters=[{"channel_type": "serial", "serial_port": lidar_port, "serial_baudrate": 460800,
                          "frame_id": "laser", "inverted": False, "angle_compensate": True, "scan_mode": "Standard"}]),
        Node(package="laser_filters", executable="scan_to_scan_filter_chain", name="scan_filter", output="screen",
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration("use_lidar"), "' == 'true' and '",
                                                     LaunchConfiguration("scan_filter"), "' == 'true'"])),
             parameters=[{"filter1": {"name": "self_box", "type": "laser_filters/LaserScanBoxFilter",
                                      "params": {"box_frame": "base_link", "invert": False,
                                                 "min_x": -0.16, "max_x": 0.078, "min_y": -0.18, "max_y": 0.18,
                                                 "min_z": -1.0, "max_z": 1.0}}}],
             remappings=[("scan", "scan_raw"), ("scan_filtered", "scan")]),
    ])
