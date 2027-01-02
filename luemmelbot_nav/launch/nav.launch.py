"""SLAM und Autopilot. Läuft gleich gegen die Simulation und gegen den Roboter, nur die Topics unterscheiden sich.

Simulation (wird von luemmelbot_sim mit slam:=true eingebunden):
  ros2 launch luemmelbot_nav nav.launch.py use_sim_time:=true course:=k_rails
Roboter (Treiber und Livox-Treiber laufen bereits):
  ros2 launch luemmelbot_nav nav.launch.py course:=k_rails cloud_topic:=/livox/lidar imu_topic:=/luemmelbot/imu \\
    wheel_frame:=odom cmd_topic:=/luemmelbot/cmd_vel lidar_frame:=livox_frame
"""
import importlib.util, math, os, xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def release_mount(variant):
    """x y z roll pitch yaw des LiDAR in base_link aus dem URDF des neuesten Releases."""
    path = os.path.join(get_package_prefix('luemmelbot_sim'), 'lib', 'luemmelbot_sim', 'robot_model.py')
    spec = importlib.util.spec_from_file_location('robot_model', path)
    robots = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(robots)
    urdf = robots.fetch('latest') / robots.VARIANTS[variant] / 'luemmelbot.urdf'
    origin = next(j for j in ET.parse(urdf).iter('joint') if j.get('name') == 'lidar_joint').find('origin')
    return [float(v) for v in (origin.get('xyz') + ' ' + origin.get('rpy')).split()]


def setup(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    bahn = {}
    if get('bahn_datei'):       # von bahn_erkennen.py
        with open(get('bahn_datei')) as f:
            bahn = yaml.safe_load(f)
    course = bahn.get('bahn', get('course'))
    sim = dict(use_sim_time=get('use_sim_time').lower() == 'true')
    mount = release_mount(get('robot'))
    icp = {
        # 2D ICP on the wall-only scan (src/wall_scan.cpp): the 3D cloud is mostly floor, which gives ICP nothing to hold on to.
        # The wheel odometry (wheel_frame -> base_link) is only the motion guess; ICP publishes the correction
        # icp_odom -> wheel_frame, so a robot pushing against a wall or slipping is pulled back by what the LiDAR sees.
        'frame_id': 'base_link', 'odom_frame_id': 'icp_odom', 'wait_for_transform': 0.2, 'expected_update_rate': 20.0,
        'guess_frame_id': get('wheel_frame'),
        'subscribe_scan': True, 'subscribe_scan_cloud': False, 'Reg/Force3DoF': 'true',
        'Icp/PointToPlane': 'false', 'Icp/Iterations': '50', 'Icp/VoxelSize': '0', 'Icp/Epsilon': '0.001',
        'Icp/MaxTranslation': '0.5', 'Icp/MaxCorrespondenceDistance': '0.1', 'Icp/OutlierRatio': '0.7',
        'Icp/CorrespondenceRatio': '0.2', 'Icp/MaxRotation': '0.35', 'Odom/ScanKeyFrameThr': '0.9', 'OdomF2M/ScanSubtractRadius': '0.02',
        'OdomF2M/ScanMaxSize': '2000', 'OdomF2M/BundleAdjustment': 'false',
    }
    mapping = {
        'frame_id': 'base_link', 'subscribe_depth': False, 'subscribe_rgb': False, 'subscribe_odom_info': True,
        'subscribe_scan_cloud': True, 'approx_sync': True, 'wait_for_transform': 0.2,
        'RGBD/ProximityBySpace': 'false', 'RGBD/ProximityMaxGraphDepth': '0', 'RGBD/ProximityPathMaxNeighbors': '1', 'RGBD/AngularUpdate': '0.05',
        'RGBD/LinearUpdate': '0.05', 'RGBD/CreateOccupancyGrid': 'false', 'Mem/NotLinkedNodesKept': 'false',
        'Mem/STMSize': '30', 'Mem/LaserScanNormalK': '20', 'Reg/Strategy': '1', 'Icp/VoxelSize': '0.05',
        'Icp/PointToPlaneK': '20', 'Icp/PointToPlaneRadius': '0', 'Icp/PointToPlane': 'true', 'Icp/Iterations': '10',
        'Icp/Epsilon': '0.001', 'Icp/MaxTranslation': '3', 'Icp/MaxCorrespondenceDistance': '0.5',
        'Icp/OutlierRatio': '0.7', 'Icp/CorrespondenceRatio': '0.2',
        # 2 cm wie das Rauschen des LiDAR; unter 30 cm sieht er nur sich selbst, einzelne Ausreißer fliegen raus
        'Grid/CellSize': '0.02', 'Grid/RangeMin': '0.3', 'Grid/NoiseFilteringRadius': '0.06', 'Grid/NoiseFilteringMinNeighbors': '3',
    }
    if course in ('labyrinth', 'k_rails', 'flat'):      # ebener Boden: alles unter den K-Rails ist Boden, sonst füllt er die Karte
        mapping.update({'Grid/NormalsSegmentation': 'false', 'Grid/MaxGroundHeight': '0.0', 'Grid/MaxObstacleHeight': '0.6'})
    # in the 30 cm lanes only the lane itself counts: scenery seen over the 20 cm walls must not steer the scan matcher
    lane = course not in ('labyrinth', 'terrain', 'flat')
    wall_scan = dict(mount=mount, lateral_gate=0.30 if lane else 0.0, range_max=3.0 if lane else 12.0, tilt_guard_deg=10.0 if lane else 20.0)      # über K-Rails kippt er im Labyrinth ständig, ohne Scan läuft die Lage mit den Rädern weg
    if bahn:
        wall_scan.update(area=[float(v) for v in bahn['bereich']], start=[float(bahn['start']['x']), float(bahn['start']['y']),
                                                                          math.radians(bahn['start']['richtung'])])
    icp_topics = [('odom', '/icp_odom'), ('odom_info', '/icp_odom_info')]
    sensors = [('lidar/points', get('cloud_topic')), ('scan_cloud', get('cloud_topic')), ('imu', get('imu_topic'))]
    actions = [
        Node(package='luemmelbot_nav', executable='wall_scan', output='screen', parameters=[sim, wall_scan], remappings=sensors),
        Node(package='luemmelbot_nav', executable='hoehenkarte', output='screen', parameters=[sim, dict(mount=mount)]),
        Node(package='rtabmap_odom', executable='icp_odometry', output='screen', parameters=[sim, icp],
             remappings=[('scan', '/wall_scan'), ('imu', get('imu_topic'))] + icp_topics),
        Node(package='rtabmap_slam', executable='rtabmap', output='screen', arguments=['-d'], parameters=[sim, mapping],
             remappings=[('scan_cloud', '/bahn_cloud'), ('imu', get('imu_topic'))] + icp_topics),
    ]
    if get('odom_topic'):       # Weg von den Rädern, Drehung vom Gyro; dann darf sonst niemand wheel_frame -> base_link senden
        actions.append(Node(package='luemmelbot_nav', executable='gyro_odom', parameters=[sim, dict(odom_frame=get('wheel_frame'))],
                            remappings=[('odom', get('odom_topic')), ('imu', get('imu_topic'))]))
    if get('lidar_frame'):      # am Roboter kennt sonst niemand die Lage des LiDAR
        flags = ('--x', '--y', '--z', '--roll', '--pitch', '--yaw')
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                            arguments=[a for f, v in zip(flags, mount) for a in (f, str(v))] + ['--frame-id', 'base_link', '--child-frame-id', get('lidar_frame')]))
    if get('autopilot').lower() == 'true' and course not in ('terrain', 'flat'):
        actions.append(Node(package='luemmelbot_nav', executable='autopilot_node.py', name='autopilot', output='screen',
                            parameters=[sim, dict(course=course, setting=get('setting'), seed=int(bahn.get('anordnung', get('seed') or 1)), cmd_topic=get('cmd_topic'))
                                        | ({f'start_{k}': float(v) for k, v in zip(('x', 'y'), (bahn['start']['x'], bahn['start']['y']))}
                                           | dict(start_yaw=math.radians(bahn['start']['richtung'])) if bahn else {})]))
    if get('rviz').lower() == 'true':
        config = os.path.join(get_package_share_directory('luemmelbot_nav'), 'config', 'slam.rviz')
        actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', config], parameters=[sim]))
    return actions


def generate_launch_description():
    defaults = dict(course='k_rails', setting='', seed='1', robot='wettbewerb', use_sim_time='false', cloud_topic='/lidar/points',
                    imu_topic='/imu', wheel_frame='wheel_odom', cmd_topic='/cmd_vel', lidar_frame='', autopilot='true', rviz='false', bahn_datei='', odom_topic='')
    return LaunchDescription([DeclareLaunchArgument(n, default_value=v) for n, v in defaults.items()] + [OpaqueFunction(function=setup)])
