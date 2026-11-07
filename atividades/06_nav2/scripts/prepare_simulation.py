"""Gera mundo local e mapa da mesma geometria; não executa SLAM."""
from pathlib import Path
import json
import hashlib
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
import yaml

ROOT = Path(__file__).resolve().parents[1]
BOXES = [
    ('parede_norte', [0, 2.5, 0.5], [5.2, .15, 1]),
    ('parede_sul', [0, -2.5, 0.5], [5.2, .15, 1]),
    ('parede_leste', [2.5, 0, .5], [.15, 5.2, 1]),
    ('parede_oeste', [-2.5, 0, .5], [.15, 5.2, 1]),
    ('caixa_central', [0, 0, .3], [.6, .8, .6]),
    ('referencia_assimetrica', [-.8, .65, .25], [.35, .35, .5]),
]


def main():
    config = ROOT / 'config'
    config.mkdir(exist_ok=True)
    shapes = []
    for name, xyz, size in BOXES:
        pose, dims = ' '.join(map(str, xyz)), ' '.join(map(str, size))
        shapes.append(f'''<model name="{name}"><static>true</static><pose>{pose} 0 0 0</pose><link name="body">
<collision name="collision"><geometry><box><size>{dims}</size></box></geometry></collision>
<visual name="visual"><geometry><box><size>{dims}</size></box></geometry><material><ambient>0.25 0.4 0.6 1</ambient><diffuse>0.25 0.4 0.6 1</diffuse></material></visual></link></model>''')
    world = '''<?xml version="1.0"?><sdf version="1.8"><world name="sri_final">
<physics name="physics" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<light name="sun" type="directional"><pose>0 0 8 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.3 -0.3 -1</direction></light>
<model name="floor"><static>true</static><link name="body"><collision name="collision"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision><visual name="visual"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry><material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual></link></model>
<include><uri>model://turtlebot3_burger</uri><name>burger</name><pose>-1.5 -1.5 0.01 0 0 0</pose></include>
''' + '\n'.join(shapes) + '\n</world></sdf>\n'
    (config / 'world.sdf').write_text(world)
    size, resolution, origin = 112, .05, -2.8
    pixels = bytearray()
    for row in range(size):
        y = origin + (size - row - .5) * resolution
        for col in range(size):
            x = origin + (col + .5) * resolution
            hit = any(abs(x-p[0]) <= s[0]/2 + .01 and abs(y-p[1]) <= s[1]/2 + .01 for _, p, s in BOXES)
            pixels.append(0 if hit else 254)
    (config / 'map.pgm').write_bytes(f'P5\n{size} {size}\n255\n'.encode() + pixels)
    (config / 'map.yaml').write_text(yaml.safe_dump({'image':'map.pgm','mode':'trinary','resolution':resolution,
        'origin':[origin, origin, 0.0],'negate':0,'occupied_thresh':.65,'free_thresh':.196},sort_keys=False))
    (config / 'geometry.json').write_text(json.dumps({'boxes':BOXES,'resolution_m':resolution,
        'origin_xy':[origin,origin],'map_source':'analytic rasterization of world collision geometry; not SLAM'},indent=2)+'\n')
    share = Path(get_package_share_directory('turtlebot3_gazebo'))
    original_model = share/'models/turtlebot3_burger/model.sdf'
    model = ET.fromstring(original_model.read_text()).find('model')
    model.set('name','burger')
    model.find('pose').text = '-1.5 -1.5 0.01 0 0 0'
    # Observador independente: não modifica massa, juntas, colisões ou controle.
    publisher = ET.SubElement(model,'plugin',filename='gz-sim-pose-publisher-system',name='gz::sim::systems::PosePublisher')
    for name, value in {'publish_model_pose':'true','publish_nested_model_pose':'true',
                        'publish_link_pose':'false','use_pose_vector_msg':'true',
                        'update_frequency':'20','topic':'/sri/ground_truth'}.items():
        ET.SubElement(publisher,name).text = value
    world = world.replace('<include><uri>model://turtlebot3_burger</uri><name>burger</name><pose>-1.5 -1.5 0.01 0 0 0</pose></include>',
                          ET.tostring(model,encoding='unicode'))
    (config/'world.sdf').write_text(world)
    (config/'model_provenance.json').write_text(json.dumps({'source':'ROBOTIS turtlebot3_gazebo installed Jazzy package',
        'source_sha256':hashlib.sha256(original_model.read_bytes()).hexdigest(),
        'changes':['model name and initial pose','PosePublisher evaluation-only observer'],
        'unchanged':['mass and inertia','collision geometry','joints','DiffDrive parameters','LiDAR']},indent=2)+'\n')
    bridge = yaml.safe_load((share/'params/turtlebot3_burger_bridge.yaml').read_text())
    bridge.append({'ros_topic_name':'/sri/truth','gz_topic_name':'/sri/ground_truth',
                   'ros_type_name':'tf2_msgs/msg/TFMessage','gz_type_name':'gz.msgs.Pose_V','direction':'GZ_TO_ROS'})
    (config/'bridge.yaml').write_text(yaml.safe_dump(bridge))
    description = (share/'urdf/turtlebot3_burger.urdf').read_text()
    (config/'robot_state.yaml').write_text(yaml.safe_dump({'robot_state_publisher':{'ros__parameters':
        {'robot_description':description,'use_sim_time':True}}}))
    nav_share = Path(get_package_share_directory('turtlebot3_navigation2'))
    params = yaml.safe_load((nav_share/'param/burger.yaml').read_text())
    # O YAML do fabricante contém map.yaml relativo; fixar o mapa gerado desta execução.
    params['map_server']['ros__parameters']['yaml_filename'] = str(config/'map.yaml')
    amcl = params['amcl']['ros__parameters']
    amcl.update(set_initial_pose=True, initial_pose={'x':-1.5,'y':-1.5,'z':0.0,'yaw':0.0},
                update_min_d=.05, update_min_a=.05)
    controller = params['controller_server']['ros__parameters']
    for name in controller.get('goal_checker_plugins', ['general_goal_checker']):
        if name in controller:
            controller[name].update(xy_goal_tolerance=.12,yaw_goal_tolerance=.15)
    for key in ['controller_server','velocity_smoother','behavior_server']:
        params.setdefault(key,{}).setdefault('ros__parameters',{})['enable_stamped_cmd_vel'] = True
    (config/'nav2_params.yaml').write_text(yaml.safe_dump(params, sort_keys=False))
    print('Mundo, mapa analítico, bridge e parâmetros gerados em',config)


if __name__ == '__main__':
    main()
