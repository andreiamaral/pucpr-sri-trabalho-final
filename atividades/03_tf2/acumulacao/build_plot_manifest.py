"""Bind the mapping figures to saved data and initial odom/world alignment."""
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
def read(name):return json.loads((ROOT/name).read_text(encoding='utf-8'))
def sha(name):return hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
selection=read('resultados/selected_run.json')
summary=read('resultados/mapping_summary.json')
origin=read('resultados/odom_origin.json')
geometry=read('resultados/geometry.json')
sensor=read('resultados/sensor_config.json')
assert summary['all_scans_transformed'] and summary['map_frame']=='odom'
assert geometry['frame']=='world'
assert sensor['base_to_lidar_quaternion_xyzw']==[0,0,0,1]
x0,y0=origin['truth_world_position'][:2]
a=origin['truth_world_yaw']
def align(x,y):
    dx,dy=x-x0,y-y0
    return [math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy]
polygons=[]
for obstacle in geometry['obstacles']:
    x,y,_=obstacle['center'];sx,sy,_=obstacle['size']
    corners=[(x-sx/2,y-sy/2),(x+sx/2,y-sy/2),(x+sx/2,y+sy/2),(x-sx/2,y+sy/2)]
    polygons.append({'name':obstacle['name'],'xy':[align(*p) for p in corners]})
points='resultados/points_odom.csv'
trajectory='resultados/trajectory.csv'
manifest={
    'selected_run':selection['folder'],
    'subtitle':f"TurtleBot3 Burger · Webots / ROS 2 Jazzy · {summary['scans_processed']} varreduras transformadas",
    'points':{'path':points,'sha256':sha(points),'columns':{
        't':'t_sim','x_local':'x_lidar','y_local':'y_lidar',
        'x_odom':'x_odom','y_odom':'y_odom','x_truth':'x_truth','y_truth':'y_truth'}},
    'trajectory':{'path':trajectory,'sha256':sha(trajectory),'columns':{
        't':'t_sim','x_odom':'odom_x','y_odom':'odom_y',
        'x_truth':'truth_x','y_truth':'truth_y'}},
    'geometry_polygons':polygons,
    'geometry_frame':'world rotated and translated by the recorded initial XY/yaw alignment, for evaluation only',
    'geometry_source_sha256':sha('resultados/geometry.json'),
    'origin_source_sha256':sha('resultados/odom_origin.json'),
    'local_control_sensor_offset_xyz':sensor['base_to_lidar_xyz'],
    'local_control_definition':'Same measured rays, with base fixed at odom origin for all scans; only the actual sensor mounting is retained. No motion compensation.',
    'display_policy':'All valid points are plotted. No spatial thinning or invented surface filling.'}
(ROOT/'plot_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print(json.dumps({'selected_run':selection['folder'],'points':summary['points_accumulated'],'geometry_objects':len(polygons)}))
