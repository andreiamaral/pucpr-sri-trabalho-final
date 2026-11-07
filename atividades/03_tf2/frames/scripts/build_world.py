from pathlib import Path
import xml.etree.ElementTree as ET

OFFSETS = {
    'base_footprint': [0,0,-.16], 'lidar_link': [0,0,.20],
    'wheel_fl_link': [.18,.14,-.03], 'wheel_fr_link': [.18,-.14,-.03],
    'wheel_rl_link': [-.18,.14,-.03], 'wheel_rr_link': [-.18,-.14,-.03],
}

def build(path):
    sdf=ET.Element('sdf',version='1.9');world=ET.SubElement(sdf,'world',name='tf_demo_world')
    physics=ET.SubElement(world,'physics',name='1ms',type='ignored')
    ET.SubElement(physics,'max_step_size').text='.001';ET.SubElement(physics,'real_time_factor').text='1'
    for name in ['Physics','UserCommands','SceneBroadcaster']:
        filename={'Physics':'physics','UserCommands':'user-commands','SceneBroadcaster':'scene-broadcaster'}[name]
        ET.SubElement(world,'plugin',filename=f'gz-sim-{filename}-system',name=f'gz::sim::systems::{name}')
    model=ET.SubElement(world,'model',name='tf_demo_robot',canonical_link='base_link')
    ET.SubElement(model,'static').text='true';ET.SubElement(model,'pose').text='0 0 .16 0 0 0'
    base=ET.SubElement(model,'link',name='base_link')
    ET.SubElement(base,'pose').text='0 0 0 0 0 0'
    visual=ET.SubElement(base,'visual',name='base_visual');geometry=ET.SubElement(visual,'geometry');box=ET.SubElement(geometry,'box');ET.SubElement(box,'size').text='.42 .22 .08'
    material=ET.SubElement(visual,'material');ET.SubElement(material,'diffuse').text='.2 .4 .8 1'
    for name,xyz in OFFSETS.items():
        link=ET.SubElement(model,'link',name=name)
        ET.SubElement(link,'pose',relative_to='base_link').text=' '.join(map(str,xyz))+' 0 0 0'
        if name!='base_footprint':
            visual=ET.SubElement(link,'visual',name=name+'_visual')
            # Visual-cylinder orientation only: link-frame RPY remains zero.
            if name.startswith('wheel_'):ET.SubElement(visual,'pose').text='0 0 0 1.5707963267948966 0 0'
            geometry=ET.SubElement(visual,'geometry');cylinder=ET.SubElement(geometry,'cylinder')
            ET.SubElement(cylinder,'radius').text='.13' if name.startswith('wheel_') else '.04'
            ET.SubElement(cylinder,'length').text='.04'
            material=ET.SubElement(visual,'material');ET.SubElement(material,'diffuse').text='.15 .15 .15 1' if name.startswith('wheel_') else '.9 .2 .1 1'
        joint=ET.SubElement(model,'joint',name=name+'_fixed',type='fixed')
        ET.SubElement(joint,'parent').text='base_link';ET.SubElement(joint,'child').text=name
    publisher=ET.SubElement(model,'plugin',filename='gz-sim-pose-publisher-system',name='gz::sim::systems::PosePublisher')
    for name,value in [('publish_model_pose','true'),('publish_link_pose','true'),('publish_collision_pose','false'),('publish_visual_pose','false'),('publish_nested_model_pose','false'),('use_pose_vector_msg','true'),('static_publisher','false'),('update_frequency','20')]:
        ET.SubElement(publisher,name).text=value
    ET.indent(sdf,space='  ');ET.ElementTree(sdf).write(path,encoding='utf-8',xml_declaration=True)

if __name__=='__main__':build(Path(__file__).resolve().parents[1]/'tf_demo.sdf')
