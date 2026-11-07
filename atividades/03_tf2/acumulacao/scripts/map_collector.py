#!/usr/bin/env python3
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import Buffer,TransformListener
from rosidl_runtime_py.convert import message_to_ordereddict

def ns(stamp):return stamp.sec*1000000000+stamp.nanosec
def encode(x):
    if isinstance(x,float) and not math.isfinite(x):return 'NaN' if math.isnan(x) else ('Infinity' if x>0 else '-Infinity')
    if isinstance(x,dict):return {k:encode(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [encode(v) for v in x]
    return x
def quaternion_rotate(q,p):
    x,y,z,w=q;px,py,pz=p
    tx,ty,tz=2*(y*pz-z*py),2*(z*px-x*pz),2*(x*py-y*px)
    return [px+w*tx+y*tz-z*ty,py+w*ty+z*tx-x*tz,pz+w*tz+x*ty-y*tx]
def apply_transform(t,p):
    q=t.transform.rotation;v=t.transform.translation;rot=quaternion_rotate([q.x,q.y,q.z,q.w],p)
    return [rot[0]+v.x,rot[1]+v.y,rot[2]+v.z]
def align_world(point,origin):
    x0,y0=origin['truth_world_position'][:2];a=origin['truth_world_yaw'];dx,dy=point[0]-x0,point[1]-y0
    return [math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy,point[2]]

class Collector(Node):
    def __init__(self,folder):
        super().__init__('odom_point_accumulator',parameter_overrides=[Parameter('use_sim_time',Parameter.Type.BOOL,True)])
        self.folder=folder;self.logs={name:(folder/name).open('w') for name in ['scans.jsonl','odom.jsonl','tf.jsonl','tf_static.jsonl','clock.jsonl','encoders_ros.jsonl','truth_ros.jsonl','cmd_vel.jsonl','scan_transforms.jsonl','scan_filtering.jsonl']}
        self.points_file=(folder/'points_odom.csv').open('w',newline='');self.points=csv.DictWriter(self.points_file,fieldnames=['t_sim','scan_id','beam_index','angle_rad','range_m','x_lidar','y_lidar','z_lidar','x_odom','y_odom','z_odom','x_truth','y_truth','z_truth']);self.points.writeheader()
        self.coverage_file=(folder/'coverage.csv').open('w',newline='');self.coverage=csv.DictWriter(self.coverage_file,fieldnames=['t_sim','scan_id','valid_points','cumulative_points','new_cells_0p10m','cumulative_cells_0p10m']);self.coverage.writeheader()
        self.pending=[];self.seen={};self.truth={};self.origin=None;self.cells=set();self.rejected=Counter();self.scan_failures=[];self.point_count=0;self.processed=0;self.duplicates=0;self.first_stamp=None;self.last_stamp=None;self.start=time.monotonic();self.done=False
        self.buffer=Buffer(cache_time=Duration(seconds=120),node=self);self.listener=TransformListener(self.buffer,self)
        self.create_subscription(LaserScan,'/mestrado_mapa/scan',self.on_scan,100)
        self.create_subscription(Odometry,'/mestrado_mapa/odom',lambda m:self.log('odom.jsonl',m),200)
        self.create_subscription(TFMessage,'/tf',lambda m:self.log('tf.jsonl',m),200)
        sq=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage,'/tf_static',lambda m:self.log('tf_static.jsonl',m),sq)
        self.create_subscription(Clock,'/clock',lambda m:self.log('clock.jsonl',m),200)
        self.create_subscription(String,'/mestrado_mapa/encoders',lambda m:self.log_plain('encoders_ros.jsonl',json.loads(m.data)),200)
        self.create_subscription(String,'/mestrado_mapa/ground_truth',self.on_truth,200)
        self.create_subscription(Twist,'/mestrado_mapa/cmd_vel',lambda m:self.log('cmd_vel.jsonl',m),100)

    def log_plain(self,name,doc):self.logs[name].write(json.dumps(encode(doc),allow_nan=False)+'\n')
    def log(self,name,msg):self.log_plain(name,message_to_ordereddict(msg))
    def on_truth(self,msg):
        doc=json.loads(msg.data);self.truth[doc['stamp_ns']]=doc;self.log_plain('truth_ros.jsonl',doc)
    def on_scan(self,msg):
        key=(msg.header.frame_id,msg.header.stamp.sec,msg.header.stamp.nanosec)
        doc=message_to_ordereddict(msg);doc['acquisition_key']=list(key);doc['received_monotonic']=time.monotonic()
        if key in self.seen:
            doc['duplicate_of']=self.seen[key];self.duplicates+=1;self.log_plain('scans.jsonl',doc);return
        scan_id=f'scan_{len(self.seen):05d}';self.seen[key]=scan_id;doc['scan_id']=scan_id;self.log_plain('scans.jsonl',doc)
        values=[msg.angle_min,msg.angle_max,msg.angle_increment,msg.range_min,msg.range_max,msg.scan_time,msg.time_increment]
        if msg.header.frame_id!='lidar_link' or not msg.ranges or not all(math.isfinite(v) for v in values) or msg.range_min<0 or msg.range_max<msg.range_min or msg.angle_increment==0 or msg.time_increment<0 or msg.scan_time<0 or abs(msg.angle_min+(len(msg.ranges)-1)*msg.angle_increment-msg.angle_max)>1e-5:
            self.scan_failures.append({'scan_id':scan_id,'stamp_ns':ns(msg.header.stamp),'reason':'invalid_scan_metadata_or_frame'});return
        self.pending.append((scan_id,msg,time.monotonic()))

    def process_pending(self,final=False):
        if self.origin is None and (self.folder/'odom_origin.json').exists():self.origin=json.loads((self.folder/'odom_origin.json').read_text())
        waiting=[]
        for scan_id,scan,arrival in self.pending:
            stamp_ns=ns(scan.header.stamp);query=Time.from_msg(scan.header.stamp)
            ready=self.origin is not None and stamp_ns in self.truth and self.buffer.can_transform('odom',scan.header.frame_id,query)
            if not ready:
                if final or time.monotonic()-arrival>5:
                    self.scan_failures.append({'scan_id':scan_id,'stamp_ns':stamp_ns,'reason':'missing_exact_time_tf_or_truth','tf_available':self.buffer.can_transform('odom',scan.header.frame_id,query),'truth_available':stamp_ns in self.truth})
                else:waiting.append((scan_id,scan,arrival))
                continue
            if scan.time_increment!=0:
                self.scan_failures.append({'scan_id':scan_id,'stamp_ns':stamp_ns,'reason':'noninstantaneous_scan_requires_per_beam_tf'});continue
            transform=self.buffer.lookup_transform('odom',scan.header.frame_id,query)
            tfdoc=message_to_ordereddict(transform);self.log_plain('scan_transforms.jsonl',{'scan_id':scan_id,'query_stamp_ns':stamp_ns,'transform':tfdoc,'lookup':'lookup_transform(odom, scan.header.frame_id, exact scan stamp)'})
            truth=self.truth[stamp_ns];matrix=truth['orientation_matrix'];pos=truth['position'];valid=0;rejects=[];cells_before=len(self.cells)
            for i,r in enumerate(scan.ranges):
                reason=None
                if math.isnan(r):reason='nan'
                elif math.isinf(r):reason='positive_infinity' if r>0 else 'negative_infinity'
                elif r<scan.range_min:reason='below_range_min'
                elif r>scan.range_max:reason='above_range_max'
                if reason:self.rejected[reason]+=1;rejects.append({'beam_index':i,'reason':reason});continue
                angle=scan.angle_min+i*scan.angle_increment;local=[r*math.cos(angle),r*math.sin(angle),0.0];mapped=apply_transform(transform,local)
                base=[local[0]-.03,local[1],local[2]+.173]
                world=[pos[j]+sum(matrix[3*j+k]*base[k] for k in range(3)) for j in range(3)]
                reference=align_world(world,self.origin)
                self.points.writerow({'t_sim':stamp_ns*1e-9,'scan_id':scan_id,'beam_index':i,'angle_rad':angle,'range_m':r,**dict(zip(['x_lidar','y_lidar','z_lidar'],local)),**dict(zip(['x_odom','y_odom','z_odom'],mapped)),**dict(zip(['x_truth','y_truth','z_truth'],reference))})
                self.cells.add((math.floor(mapped[0]/.1),math.floor(mapped[1]/.1)));valid+=1
            self.point_count+=valid;self.processed+=1;self.first_stamp=stamp_ns if self.first_stamp is None else self.first_stamp;self.last_stamp=stamp_ns
            self.log_plain('scan_filtering.jsonl',{'scan_id':scan_id,'stamp_ns':stamp_ns,'ranges_total':len(scan.ranges),'valid_points':valid,'rejected':rejects})
            self.coverage.writerow({'t_sim':stamp_ns*1e-9,'scan_id':scan_id,'valid_points':valid,'cumulative_points':self.point_count,'new_cells_0p10m':len(self.cells)-cells_before,'cumulative_cells_0p10m':len(self.cells)})
        self.pending=waiting

    def close(self):
        self.process_pending(final=True)
        for f in self.logs.values():f.close()
        self.points_file.close();self.coverage_file.close()
        summary={'unique_scans_received':len(self.seen),'scans_processed':self.processed,'duplicate_messages':self.duplicates,'scan_failures':self.scan_failures,'points_accumulated':self.point_count,'discarded_beams':dict(self.rejected),'unique_cells_0p10m':len(self.cells),'first_scan_stamp_ns':self.first_stamp,'last_scan_stamp_ns':self.last_stamp,'wall_elapsed_s':time.monotonic()-self.start,'map_frame':'odom','tf_query':'exact per-scan timestamp; no latest fallback','time_increment_s':0,'measurement':'instantaneous native Webots fixed Lidar image','all_scans_transformed':len(self.scan_failures)==0 and self.processed==len(self.seen)}
        (self.folder/'mapping_summary.json').write_text(json.dumps(summary,indent=2)+'\n')

def main():
    p=argparse.ArgumentParser();p.add_argument('--folder',required=True);a=p.parse_args();folder=Path(a.folder);rclpy.init();node=Collector(folder)
    try:
        while not (folder/'STOP_COLLECTOR').exists() and time.monotonic()-node.start<180:
            rclpy.spin_once(node,timeout_sec=.02);node.process_pending()
        end=time.monotonic()+.3
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01);node.process_pending()
    finally:node.close();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
