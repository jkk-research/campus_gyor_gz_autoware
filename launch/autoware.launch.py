"""campus_gyor_gz with Autoware: the simulator, the adapters and Autoware.

sensors:=false  Autoware is told the true position and traffic. Its planning_simulator.launch.xml runs with
                scenario_simulation:=true, its own switch for a simulator from outside: it brings neither a vehicle
                nor detections itself then.
sensors:=true   Autoware gets lidar, IMU, GNSS and wheel speed, and finds out both itself: e2e_simulator.launch.xml.

Arguments of the simulator (traffic_vehicles, headless ...) and of Autoware are handed on.
"""
import glob
import math
import os
import re
import sys

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'campus_gyor_gz_autoware'
# the cars of the simulator
#   model, hub               name in the Gazebo world, height of its origin above the road [m]
#   vehicle_model ... start  values of the launch arguments. The Lexus is parked beside the lanelets, where Autoware
#                            does not set off: it gets a start
#   switch, lidars           argument of the simulator for the sensors of the car, the lidars that Autoware gets
CARS = {
    'lexus3': {'model': 'lexus', 'hub': 0.386,
               'vehicle_model': 'sample_vehicle', 'sensor_model': 'sample_sensor_kit',      # of Autoware, the same RX450h
               'base_link_height': '0.0', 'start': '39.0,-59.4,-2.1,-2.153',
               'switch': 'lexus_sensors', 'lidars': {'os_center': '/lexus3/os_center/points',
                                                     'os_left': '/lexus3/os_left/points',
                                                     'os_right': '/lexus3/os_right/points'}},
    'nissan9': {'model': 'leaf', 'hub': 0.300,
                'vehicle_model': 'nissan_vehicle', 'sensor_model': 'nissan_sensor_kit',     # jkk-research/autoware_launch
                'base_link_height': '0.33', 'start': '',
                'switch': 'nissan_sensors', 'lidars': {'ouster': '/nissan9/os_driver/points'}}}
CACHE = os.path.join(os.path.expanduser('~'), '.cache', 'campus_gyor_gz')
LANELET = os.path.join(CACHE, 'lanelet2_map_2026_12_03.osm')            # where lanelet.launch.py of the simulator puts it, too
LANELET_URL = 'https://raw.githubusercontent.com/jkk-research/lanelet2_maps/refs/heads/main/GyorUni/lanelet2_map_2026_12_03.osm'


def share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def make_map():
    """Map folder for Autoware out of what the simulator has: its lanelet2 map and its models as point cloud."""
    if not os.path.isfile(LANELET):
        raise RuntimeError(f'the lanelet2 map is missing. Fetch it with\n\n  wget -P {CACHE} {LANELET_URL}\n\n'
                           'or give map_path:=<folder of an Autoware map>')
    folder = os.path.join(CACHE, 'autoware_map')
    os.makedirs(folder, exist_ok=True)
    link = os.path.join(folder, 'lanelet2_map.osm')
    if os.path.lexists(link):
        os.remove(link)
    os.symlink(LANELET, link)
    with open(os.path.join(folder, 'map_projector_info.yaml'), 'w') as fh:
        fh.write('projector_type: Local\n')
    cloud, models = os.path.join(folder, 'pointcloud_map.pcd'), share('campus_gyor_gz_description', 'models')
    world, scripts = share('campus_gyor_gz_gazebo', 'worlds', 'campus_gyor.sdf'), os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE)
    sources = [*glob.glob(os.path.join(models, 'campus_gyor_*', '**'), recursive=True), world, LANELET,
               os.path.join(scripts, 'pointcloud_map.py')]
    if not os.path.isfile(cloud) or os.path.getmtime(cloud) < max(os.path.getmtime(f) for f in sources if os.path.isfile(f)):
        print('making the point cloud map of the simulated campus, once', flush=True)
        sys.path.insert(0, scripts)
        from pointcloud_map import pointcloud, write
        write(cloud, pointcloud(world, models, LANELET))
    return folder


def world_with_start(world, car, start):
    """Copy of the world with the car at its start, so that the traffic leaves this place free. The parking bay of the
    Lexus goes to the Nissan, which would block a street otherwise, unless the Lexus starts there."""
    def put(model, pose):
        return re.sub(rf'(<uri>model://{model}</uri>.*?<pose>).*?(?=</pose>)', rf'\g<1>{pose}', text, count=1, flags=re.S)
    with open(world) as fh:
        text = fh.read()
    x, y, z, yaw = map(float, start.split(','))
    if car['model'] == 'lexus':
        bay = re.search('<uri>model://lexus</uri>.*?<pose>(.*?)</pose>', text, re.S).group(1)
        if math.dist((x, y), map(float, bay.split()[:2])) > 10:
            text = put('leaf', bay)
    text = put(car['model'], f'{x} {y} {z + car["hub"] + 0.02:.3f} 0 0 {yaw}')
    path = os.path.join(CACHE, 'autoware_world.sdf')
    with open(path, 'w') as fh:
        fh.write(text)
    return path


def changed(source, name, change):
    """Path of a changed copy of a configuration file."""
    with open(source) as fh:
        config = yaml.safe_load(fh)
    path = os.path.join(CACHE, name)
    with open(path, 'w') as fh:
        yaml.safe_dump(change(config), fh)
    return path


def quicker_diagnostics():
    """Autoware's API nodes report once in 1 s, and after 1 s without a report Autoware brakes hard. In simulation
    time both timers run in step, so that this would happen every second."""
    def change(nodes):
        for node in nodes.values():
            if 'diagnostic_updater' in node['ros__parameters']:
                node['ros__parameters']['diagnostic_updater']['period'] = 0.4
        return nodes
    source = share('autoware_default_adapi_universe', 'config', 'default_adapi.param.yaml')
    return changed(source, 'autoware_adapi.yaml', change)


def look_at_the_car():
    """Autoware's RViz2 starts at the middle of the map, here at the car. Seen from above, because in a slanted view a goal
    lands beside the place one clicks on: RViz2 takes the ground for z = 0, the roads are 2 m below to 6 m above it."""
    def change(config):
        views = config['Visualization Manager']['Views']
        for view in views['Current'], *views['Saved']:
            if view['Target Frame'] == 'viewer':
                view.update({'Target Frame': 'base_link', 'Scale': 5})
        return config
    return changed(share('autoware_launch', 'rviz', 'autoware.rviz'), 'autoware.rviz', change)


def detector(context):
    """Arguments of Autoware for finding the traffic: its neural network, or groups of points where it cannot run
    (Autoware built without CUDA, or without its models)."""
    chosen = context.launch_configurations.get('lidar_detection_model', '')
    if not chosen:
        data = context.launch_configurations.get('data_path', os.path.expanduser('~/autoware_data'))
        try:
            share('autoware_lidar_centerpoint')
            models = any(os.path.isdir(os.path.join(data, *path, 'lidar_centerpoint')) for path in ((), ('ml_models',)))
        except PackageNotFoundError:
            models = False
        chosen = 'centerpoint' if models else 'clustering'
        if not models:
            print('no lidar_centerpoint in Autoware or its models in ~/autoware_data: detection by clustering', flush=True)
    return {'lidar_detection_model': chosen, 'use_multi_channel_tracker_merger': str(chosen != 'clustering').lower()}


def everything(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def on(name):
        return value(name).lower() in ('true', '1', 'yes', 'on')

    os.makedirs(CACHE, exist_ok=True)
    car = CARS[value('vehicle')]
    model, kit, height, start = (value(name) or car[name] for name in ('vehicle_model', 'sensor_model', 'base_link_height', 'start'))
    if start == 'stay' or not on('simulator') and not value('start'):     # a car that is out already is not called back
        start = ''
    parameters = {'vehicle': value('vehicle'), 'base_link_height': float(height)}

    def adapter(name, **more):
        return Node(package=PACKAGE, executable=name, namespace='simulation', output='screen', parameters=[{**parameters, **more}])
    actions = [adapter('autoware_vehicle.py', localization=not on('sensors'), start='' if on('simulator') else start),
               adapter('autoware_sensing.py', lidars=list(car['lidars'].values())) if on('sensors') else adapter('autoware_perception.py')]

    def include(path, arguments):
        # a group of its own: both sides have arguments of the same name (rviz)
        return GroupAction([IncludeLaunchDescription(AnyLaunchDescriptionSource(path), launch_arguments=arguments.items())])
    if on('simulator'):
        # Autoware has some 130 nodes, and each of them wakes up at every tick of the clock
        arguments = {'rviz': 'false', 'clock_rate': context.launch_configurations.get('clock_rate', '50')}
        if start:
            world = context.launch_configurations.get('world', share('campus_gyor_gz_gazebo', 'worlds', 'campus_gyor.sdf'))
            arguments['world'] = world_with_start(world, car, start)
        if on('sensors'):
            arguments[car['switch']] = ','.join([context.launch_configurations.get(car['switch'], 'none'), *car['lidars']])
            arguments['gnss_imu_noise'] = context.launch_configurations.get('gnss_imu_noise', 'true')
        actions.append(include(share('campus_gyor_gz_application', 'launch', 'application.launch.py'), arguments))
    if on('autoware'):
        for package in 'autoware_launch', *(f'{q}_{part}' for q in (model, kit) for part in ('description', 'launch')):
            try:
                share(package)
            except PackageNotFoundError:
                raise RuntimeError(f'{package} not found. Source Autoware before this workspace; for the choice of the car '
                                   'see vehicle_model and sensor_model in the README') from None
        arguments = {'map_path': os.path.expanduser(value('map_path')) or make_map(), 'vehicle_model': model,
                     'sensor_model': kit, 'rviz': value('rviz'), 'default_adapi_param_path': quicker_diagnostics(),
                     'rviz_config': context.launch_configurations.get('rviz_config') or look_at_the_car()}
        if on('sensors'):
            actions += [
                include(share('autoware_vehicle_velocity_converter', 'launch', 'vehicle_velocity_converter.launch.xml'), {
                    'input_vehicle_velocity_topic': '/vehicle/status/velocity_status',
                    'output_twist_with_covariance': '/sensing/vehicle_velocity_converter/twist_with_covariance'}),
                include(share('autoware_launch', 'launch', 'e2e_simulator.launch.xml'), {
                    **arguments, 'vehicle': 'true', 'sensing': 'false', 'use_traffic_light_recognition': 'false', 'is_simulation': 'true',
                    'enable_all_modules_auto_mode': 'true', **detector(context)})]
        else:
            actions.append(include(share('autoware_launch', 'launch', 'planning_simulator.launch.xml'),
                                   {**arguments, 'scenario_simulation': 'true'}))
    return actions


def generate_launch_description():
    def argument(name, default, description, **more):
        return DeclareLaunchArgument(name, default_value=default, description=description, **more)
    return LaunchDescription([
        argument('vehicle', 'lexus3', 'car of the simulator that Autoware drives', choices=list(CARS)),
        argument('sensors', 'false', 'Autoware localizes itself and finds the traffic with the sensors of the car '
                 '(false: it is told the true position and traffic)'),
        argument('vehicle_model', '', 'Autoware vehicle model; empty: the one of the car'),
        argument('sensor_model', '', 'Autoware sensor kit; empty: the one of the car'),
        argument('base_link_height', '', 'height of the base_link of vehicle_model above the road [m]; empty: as known'),
        argument('start', '', 'x,y,z,yaw on the road where the car is put first | stay; empty: a place on a lanelet'),
        argument('map_path', '', 'folder of an Autoware map; empty: made from the lanelet2 map of the simulator'),
        argument('simulator', 'true', 'start the simulator (false: it runs already)'),
        argument('autoware', 'true', 'start Autoware (false: only the simulator and the adapters)'),
        argument('rviz', 'true', "Autoware's RViz2"),
        OpaqueFunction(function=everything),
    ])
