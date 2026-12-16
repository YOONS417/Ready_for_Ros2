from setuptools import setup

package_name = 'webots_ros2_limo'
data_files = []
data_files.append(('share/ament_index/resource_index/packages', ['resource/' + package_name]))
data_files.append(('share/' + package_name + '/protos', [
    'protos/LimoFourDiff.proto',
    'protos/LimoMecanum.proto',
]))
data_files.append(('share/' + package_name + '/protos/meshes', [
    'protos/meshes/limo_base.dae',
    'protos/meshes/limo_wheel.dae',
]))
data_files.append(('share/' + package_name + '/worlds', [
    'worlds/limo_world.wbt',
    'worlds/limo_world_mecanum.wbt',
]))
data_files.append(('share/' + package_name + '/resource', [
    'resource/limo.urdf',
    'resource/limo_lds_2d.lua',
    'resource/limo_world_map.yaml',
    'resource/limo_world_map.pgm',
]))
for drive in ('diff', 'mecanum'):
    data_files.append(('share/' + package_name + '/resource/' + drive, [
        'resource/' + drive + '/ros2control.yaml',
        'resource/' + drive + '/nav2_params.yaml',
    ]))
data_files.append(('share/' + package_name + '/launch', [
    'launch/robot_launch.py',
    'launch/cartographer_launch.py',
    'launch/nav2_launch.py',
    'launch/mission_launch.py',
]))
data_files.append(('share/' + package_name + '/config', [
    'config/real_params.yaml',
    'config/sim_params.yaml',
]))
data_files.append(('share/' + package_name + '/depth_3d_scan', [
    'depth_3d_scan/auto_scan_node.py',
    'depth_3d_scan/shrink_bag.py',
]))
data_files.append(('share/' + package_name + '/rviz', ['rviz/limo_cartographer.rviz']))
data_files.append(('share/' + package_name + '/arduino/mq3_serial', [
    'arduino/mq3_serial/mq3_serial.ino',
]))
data_files.append(('share/' + package_name + '/arduino/scd41_serial', [
    'arduino/scd41_serial/scd41_serial.ino',
]))
data_files.append(('share/' + package_name + '/arduino/scd30_serial', [
    'arduino/scd30_serial/scd30_serial.ino',
]))
data_files.append(('share/' + package_name, ['package.xml']))


setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='inmojang',
    maintainer_email='inmo.jang@kau.ac.kr',
    description='AgileX LIMO (four-wheel diff / mecanum) Webots & Real-Robot Mission Stack.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'scd30_serial_bridge = webots_ros2_limo.scd30_serial_bridge:main',
            'scd30_characterization_logger = webots_ros2_limo.scd30_characterization_logger:main',
            'navigation_action_server = webots_ros2_limo.navigation_action_server:main',
            'gas_tracker_action_server = webots_ros2_limo.gas_tracker_action_server:main',
            'mission_bt_node = webots_ros2_limo.mission_bt_node:main',
            'limo_gauge_demo = webots_ros2_limo.limo_gauge_demo:main',
            'mock_team_tester = webots_ros2_limo.mock_team_tester:main',
        ],
    },
)