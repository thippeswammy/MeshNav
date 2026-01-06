import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_name = 'vehicle_3d_navigation'
    pkg_dir = get_package_share_directory(pkg_name)

    # Set Ignition Gazebo IP
    os.environ['IGN_IP'] = '127.0.0.1'

    # Paths
    # Note: Mesh navigation visualization needs specific plugins, assuming rviz config is updated or we use a basic one
    # Ideally should use one that has Mesh Display enabled
    rviz_config = os.path.join(pkg_dir, 'config', 'rviz_navigation.rviz') 
    
    lidarslam_config = os.path.join(pkg_dir, 'config', 'lidarslam_3d.yaml')
    mbf_config = os.path.join(pkg_dir, 'config', 'mbf_mesh.yaml')
    world_path = os.path.join(pkg_dir, 'worlds', 'uneven_terrain.world')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'same_vehicle.urdf.xacro')

    # Map paths
    # Note: Mesh navigation needs a PLY file for the geometry and HDF5 for data
    default_mesh_map = os.path.join(pkg_dir, 'maps_uneven', 'triangle_mesh.ply')
    # The working path (HDF5) typically lives where we have write access or is pre-generated
    # If perfect_map.h5 exists, we use it. If not, it will be created.
    default_mesh_working = os.path.join(pkg_dir, 'maps_uneven', 'triangle_mesh.h5')

    # Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    mesh_map_path = LaunchConfiguration('mesh_map_path', default=default_mesh_map)
    mesh_map_working_path = LaunchConfiguration('mesh_map_working_path', default=default_mesh_working)

    # Process URDF
    doc = xacro.process_file(urdf_path)
    robot_description = doc.toxml()

    # 1. Gazebo & Spawning
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
             os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_path}'}.items(),
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'my_bot', '-z', '0.5'],
        output='screen'
    )
    
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}]
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_sensors',
        arguments=[
            '/model/my_bot/cmd_vel@geometry_msgs/msg/TwistStamped@gz.msgs.Twist',
            '/model/my_bot/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            '/model/my_bot/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/model/my_bot/points/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            '/model/my_bot/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
            '/model/my_bot/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            '/model/my_bot/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/world/uneven_terrain/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'
        ],
        remappings=[
            ('/model/my_bot/points/points', '/model/my_bot/cloud'),
            ('/model/my_bot/joint_states', '/joint_states'),
            ('/model/my_bot/cmd_vel', '/cmd_vel'),
            ('/model/my_bot/imu', '/imu'),
            ('/world/uneven_terrain/clock', '/clock')
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )
    
    bridge_tf = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_tf',
        arguments=['/model/my_bot/tf_odom@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
        remappings=[('/model/my_bot/tf_odom', '/tf')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    # 2. Localization (Lidarslam / Scan Matcher)
    # Provides map->odom transform using the pointcloud map
    # We still rely on the 'pcd_to_gridmap' simply to publish the map pointcloud for the scanmatcher?
    # NO: The scan_matcher needs 'map' inputs. 
    # If we remove pcd_to_gridmap, who publishes /map_cloud?
    # We should keep pcd_to_gridmap ONLY for publishing the pointcloud for localization
    # OR configure scan_matcher to load the PCD itself if supported (usually it subscribes to topic or map server)
    # In `lidarslam_3d.yaml`, scan_matcher subscribes to 'map' topic.
    # So we MUST run pcd_to_gridmap_node OR a map_server equivalent for PCD.
    
    # Let's keep pcd_to_gridmap but we can disable the grid map publishing part 
    # if it consumes too much CPU, but it's fine for now as it provides /map_cloud
    pcd_to_gridmap = Node(
        package=pkg_name,
        executable='pcd_to_gridmap_node',
        parameters=[{
            'pcd_filename': os.path.join(pkg_dir, 'maps_uneven', 'perfect_map.pcd'),
            'resolution': 0.1,
            'map_frame_id': 'map',
            'max_slope_deg': 45.0, # looser slope for publishing map
            'use_sim_time': use_sim_time
        }],
        output='screen'
    )

    scan_matcher = Node(
        package='scanmatcher',
        executable='scanmatcher_node',
        name='scan_matcher',
        parameters=[lidarslam_config, {'use_sim_time': use_sim_time}],
        remappings=[
            ('input_cloud', '/model/my_bot/cloud'), 
            ('imu', '/model/my_bot/imu'),
            ('odom', '/model/my_bot/odometry'),
            ('map', '/map_cloud') # Subscribes to map cloud published by pcd_to_gridmap
        ],
        output='screen'
    )

    # 3. Mesh Navigation (Move Base Flex)
    mesh_nav_server = Node(
        name="move_base_flex",
        package="mbf_mesh_nav",
        executable="mbf_mesh_nav",
        remappings=[
            ("/move_base_flex/cmd_vel", "/cmd_vel"),
            ("/move_base_flex/odom", "/model/my_bot/odometry"), # Ensure it gets odom
        ],
        parameters=[
            mbf_config,
            {
                "mesh_map.mesh_file": mesh_map_path,
                "mesh_map.mesh_working_file": mesh_map_working_path,
                "use_sim_time": use_sim_time
            }
        ],
        output='screen'
    )

    # RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    goal_bridge = Node(
        package=pkg_name,
        executable='simple_mbf_goal_bridge.py',
        name='simple_mbf_goal_bridge',
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('mesh_map_path', default_value=default_mesh_map),
        
        gazebo,
        spawn_entity,
        robot_state_publisher,
        bridge,
        bridge_tf,
        
        pcd_to_gridmap,
        scan_matcher,
        
        mesh_nav_server,
        goal_bridge,
        rviz
    ])
