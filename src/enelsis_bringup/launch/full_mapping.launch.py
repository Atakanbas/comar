from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    bringup_dir = get_package_share_directory('enelsis_bringup')
    desc_dir = get_package_share_directory('enelsis_robot_description')

    ydlidar_yaml = os.path.join(bringup_dir, 'config', 'ydlidar_g2.yaml')
    rf2o_yaml    = os.path.join(bringup_dir, 'config', 'rf2o.yaml')
    ekf_yaml     = os.path.join(bringup_dir, 'config', 'ekf.yaml')
    slam_yaml    = os.path.join(bringup_dir, 'config', 'slam_toolbox.yaml')
    urdf_path    = os.path.join(desc_dir, 'urdf', 'enelsis.urdf')
    rviz_config  = os.path.join(bringup_dir, 'config', 'enelsis_mapping.rviz')

    # ============================================
    # STATIC TF (robot_state_publisher)
    # ============================================
    # URDF'den: base_footprint -> base_link -> laser_frame, base_link -> imu_link
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        arguments=[urdf_path],
    )

    # ============================================
    # YDLIDAR G2 Driver
    # ============================================
    # Output: /scan (direkt RF2O ve SLAM için)
    # NOT: Scan preprocessing geçici olarak kapalı (debug için)
    #      Preprocessing açmak için: ydlidar -> /scan_raw, scan_preprocessor ekle
    ydlidar = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[ydlidar_yaml],
        # Remapping kaldırıldı - direkt /scan yayınla (preprocessing kapalı)
    )

    # ============================================
    # Scan Preprocessor (Production Kalitesi) - GEÇİCİ OLARAK KAPALI
    # ============================================
    # Input: /scan_raw (ham scan)
    # Output: /scan (temizlenmiş scan - RF2O ve SLAM için)
    # Görev: Range clipping, outlier filtering → motion distortion ve gürültüyü azaltır
    # NOT: Debug için geçici olarak kapalı - YDLIDAR direkt /scan yayınlıyor
    # scan_preprocessor_script = os.path.join(bringup_dir, 'scripts', 'scan_preprocessor.py')
    # scan_preprocessor = ExecuteProcess(
    #     cmd=['python3', scan_preprocessor_script],
    #     output='screen',
    #     name='scan_preprocessor',
    # )

    # ============================================
    # RF2O Laser Odometry
    # ============================================
    # Input: /scan
    # Output: /rf2o/odom (nav_msgs/Odometry, frame_id: odom, child_frame_id: base_link)
    # NOT: publish_tf: false (EKF ile çakışmayı önlemek için)
    # NOT: Remapping ekleniyor - config dosyası yüklenmeyebilir
    # KRİTİK: RF2O IMU beklemeden başlamasın diye 5 saniye delay eklendi
    #         Bu süre IMU bridge'in başlaması ve topic yayınlaması için yeterli
    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[rf2o_yaml],
        remappings=[
            ('/laser_scan', '/scan'),  # RF2O default: /laser_scan -> /scan
            ('/odom_rf2o', '/rf2o/odom'),  # RF2O default: /odom_rf2o -> /rf2o/odom
        ]
    )

    # RF2O'yu IMU bridge'den sonra başlat (5 saniye delay)
    # Bu, IMU topic'inin gelmesini bekler ve drift'i önler
    rf2o_delayed = TimerAction(
        period=5.0,
        actions=[rf2o]
    )

    # ============================================
    # Covariance Fixer
    # ============================================
    # RF2O ve IMU covariance'larını düzeltir (0 olanları makul değerlerle doldurur)
    # Input: /rf2o/odom, /imu/data
    # Output: /rf2o/odom_cov, /imu/data_cov
    # NOT: Executable'ı direkt Python script olarak çalıştır (ROS2 launch sorunu için)
    cov_fixer_script = os.path.join(bringup_dir, 'scripts', 'cov_fixer.py')
    cov_fixer = ExecuteProcess(
        cmd=['python3', cov_fixer_script],
        output='screen',
        name='cov_fixer',
    )

    # ============================================
    # PX4 IMU Bridge
    # ============================================
    # Input: /fmu/out/vehicle_attitude, /fmu/out/sensor_combined
    # Output: /imu/data (sensor_msgs/Imu, frame_id: imu_link)
    px4_imu = Node(
        package='enelsis_px4_bridge',
        executable='px4_to_imu_bridge',
        name='px4_to_imu_bridge',
        output='screen',
        parameters=[{
            'att_topic': '/fmu/out/vehicle_attitude',
            'sc_topic':  '/fmu/out/sensor_combined',
            'imu_frame': 'imu_link',
            'imu_topic': '/imu/data',
        }]
    )

    # ============================================
    # Wheel Odometry Publisher (Ackermann Kinematics)
    # ============================================
    # Input: /fmu/out/wheel_encoders (px4_msgs/WheelEncoders via DDS)
    # Output: /wheel_odom (nav_msgs/Odometry)
    # NOTE: publish_tf: False (EKF TF'i yayınlar)
    wheel_odom = Node(
        package='enelsis_px4_bridge',
        executable='wheel_odometry_publisher',
        name='wheel_odometry_publisher',
        output='screen',
        parameters=[{
            'wheelbase': 0.9,        # 90cm ön-arka teker arası mesafe
            'track_width': 0.5,      # 50cm sol-sağ teker arası mesafe
            'publish_tf': False,     # EKF zaten odom->base_link TF'i yayınlıyor
        }]
    )

    # ============================================
    # EKF Filter (robot_localization)
    # ============================================
    # Input: /rf2o/odom_cov (x, y, yaw, vx, vy, vyaw), /imu/data_cov (vyaw), /wheel_odom (x, y, vx, vy)
    # Output: /odometry/filtered (nav_msgs/Odometry) + TF: odom -> base_link
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_yaml],
        remappings=[
            ('/odometry/filtered', '/odometry/filtered'),
        ]
    )

    # ============================================
    # SLAM Toolbox
    # ============================================
    # Input: /scan, TF: odom -> base_link (EKF'den)
    # Output: /map (nav_msgs/OccupancyGrid) + TF: map -> odom
    # NOT: SLAM Toolbox odometry'yi TF'den okur (odom -> base_link transform)
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_yaml],
    )

    # ============================================
    # RViz2
    # ============================================
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
    )

    return LaunchDescription([
        robot_state_publisher,  # Static TF: base_footprint -> base_link -> laser_frame, imu_link
        ydlidar,                # /scan yayınlar (direkt - preprocessing kapalı)
        # scan_preprocessor,    # GEÇİCİ OLARAK KAPALI (debug için)
        px4_imu,                # /imu/data yayınlar (ÖNCE - RF2O bunu bekleyecek)
        rf2o_delayed,           # /rf2o/odom yayınlar (TF YAYINLAMAZ) - IMU'dan 5 saniye sonra başlar
        cov_fixer,              # Covariance düzeltir: /rf2o/odom_cov, /imu/data_cov
        wheel_odom,             # /wheel_odom yayınlar (Ackermann kinematik - TF YAYINLAMAZ)
        ekf,                    # /odometry/filtered + TF: odom -> base_link (3 sensor fusion)
        slam,                   # /map + TF: map -> odom
        rviz,                   # RViz2 (haritalama görselleştirme)
    ])
