#!/usr/bin/env python3
"""Publish actual ROS TF from observed Gazebo pose and validate same-time lookups."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, StaticTransformBroadcaster
from build_world import OFFSETS

POSES=[('identity_planar',[0,0,.16],0),('translation',[1,-.5,.16],0),('yaw_90',[1,-.5,.16],math.pi/2)]

def stamp_dict(stamp):return {'sec':stamp.sec,'nanosec':stamp.nanosec}
def stamp_ns(stamp):return stamp.sec*1000000000+stamp.nanosec
def tf_dict(t):
    v,q=t.transform.translation,t.transform.rotation
    return {'header':{'stamp':stamp_dict(t.header.stamp),'frame_id':t.header.frame_id},'child_frame_id':t.child_frame_id,
            'translation':[v.x,v.y,v.z],'quaternion_xyzw':[q.x,q.y,q.z,q.w]}
def quaternion_distance(a,b):
    # Normalize to avoid invalid acos around round-off at exact equality.
    na=math.sqrt(sum(x*x for x in a));nb=math.sqrt(sum(x*x for x in b));dot=abs(sum(x*y for x,y in zip(a,b))/(na*nb))
    return 2*math.acos(min(1,max(-1,dot)))
def mul(a,b):
    ax,ay,az,aw=a;bx,by,bz,bw=b
    return [aw*bx+ax*bw+ay*bz-az*by,aw*by-ax*bz+ay*bw+az*bx,aw*bz+ax*by-ay*bx+az*bw,aw*bw-ax*bx-ay*by-az*bz]
def rotate(q,v):return mul(mul(q,v+[0]),[-q[0],-q[1],-q[2],q[3]])[:3]
def relative(target,source):
    tp,tq=target;sp,sq=source;iq=[-tq[0],-tq[1],-tq[2],tq[3]]
    return rotate(iq,[b-a for a,b in zip(tp,sp)]),mul(iq,sq)
def expected_frames(position,yaw):
    q=[0,0,math.sin(yaw/2),math.cos(yaw/2)];result={'world':([0,0,0],[0,0,0,1]),'base_link':(position,q)}
    for name,offset in OFFSETS.items():result[name]=([a+b for a,b in zip(position,rotate(q,offset))],q)
    return result

class Experiment(Node):
    def __init__(self,folder):
        super().__init__('tf_montagem_experiment',parameter_overrides=[Parameter('use_sim_time',Parameter.Type.BOOL,True)])
        self.folder=folder;self.logs={name:(folder/name).open('w') for name in ['observed_poses.jsonl','tf_messages.jsonl','tf_static_messages.jsonl','clock.jsonl']}
        self.observed=None;self.observed_batch=None;self.first_clock=None;self.last_clock=None;self.static_sent=False;self.static_send_count=0;self.dynamic_send_count=0;self.late_received=[];self.lookups=[];self.pose_results=[];self.publishing_complete=False
        self.buffer=Buffer(cache_time=Duration(seconds=120),node=self);self.listener=TransformListener(self.buffer,self)
        self.broadcaster=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        self.create_subscription(TFMessage,'/tf_pratica/observed_poses',self.on_poses,20)
        self.create_subscription(TFMessage,'/tf',lambda m:self.log_tf('tf_messages.jsonl',m),100)
        staticq=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage,'/tf_static',lambda m:self.log_tf('tf_static_messages.jsonl',m),staticq)
        self.create_subscription(Clock,'/clock',self.on_clock,20)

    def on_clock(self,msg):
        self.last_clock=msg.clock
        if self.first_clock is None:self.first_clock=msg.clock
        self.logs['clock.jsonl'].write(json.dumps({'clock':stamp_dict(msg.clock),'received_monotonic':time.monotonic()})+'\n')

    def log_tf(self,name,msg):self.logs[name].write(json.dumps({'transforms':[tf_dict(t) for t in msg.transforms],'received_monotonic':time.monotonic()})+'\n')

    def on_poses(self,msg):
        self.log_tf('observed_poses.jsonl',msg)
        self.observed_batch=msg
        model=next((t for t in msg.transforms if t.child_frame_id in ('tf_demo_robot','/tf_demo_robot')),None)
        if model is None:return
        self.observed=model
        if self.publishing_complete:return
        if self.last_clock is None:return
        if not self.static_sent:
            transforms=[]
            for name,xyz in OFFSETS.items():
                t=TransformStamped();t.header.stamp=model.header.stamp;t.header.frame_id='base_link';t.child_frame_id=name
                t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,xyz);t.transform.rotation.w=1.0;transforms.append(t)
            self.static.sendTransform(transforms);self.static_sent=True;self.static_send_count+=1
        t=TransformStamped();t.header.stamp=model.header.stamp;t.header.frame_id='world';t.child_frame_id='base_link';t.transform=model.transform
        self.broadcaster.sendTransform(t);self.dynamic_send_count+=1

    def spin_until(self,predicate,timeout=15):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.05)
            if predicate():return
        raise TimeoutError('Condition not reached; inspect captured messages and logs.')

    def settled(self,position,yaw):
        if self.observed is None:return False
        d=tf_dict(self.observed);q=[0,0,math.sin(yaw/2),math.cos(yaw/2)]
        return math.dist(d['translation'],position)<1e-6 and quaternion_distance(d['quaternion_xyzw'],q)<1e-6

    def run(self):
        self.spin_until(lambda:self.observed is not None and self.static_sent)
        # Explicit late subscription: no new sendTransform call follows this.
        wait_until=time.monotonic()+1.0
        self.spin_until(lambda:time.monotonic()>=wait_until,3)
        staticq=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        late_started=time.monotonic();self.create_subscription(TFMessage,'/tf_static',lambda msg:self.late_received.append({'received_monotonic':time.monotonic(),'transforms':[tf_dict(t) for t in msg.transforms]}),staticq)
        self.spin_until(lambda:bool(self.late_received),5)
        late={'subscription_started_monotonic':late_started,'latency_wall_s':self.late_received[0]['received_monotonic']-late_started,'messages':self.late_received,'static_send_count_at_delivery':self.static_send_count}
        (self.folder/'late_static_subscriber.json').write_text(json.dumps(late,indent=2)+'\n')
        for name,position,yaw in POSES:
            q=[0,0,math.sin(yaw/2),math.cos(yaw/2)]
            req=f'name: "tf_demo_robot" position: {{x: {position[0]} y: {position[1]} z: {position[2]}}} orientation: {{x: 0 y: 0 z: {q[2]} w: {q[3]}}}'
            cmd=['gz','service','-s','/world/tf_demo_world/set_pose','--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','4000','--req',req]
            result=subprocess.run(cmd,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=7)
            (self.folder/(name+'_set_pose.log')).write_text(result.stdout)
            if result.returncode or 'data: true' not in result.stdout:raise RuntimeError('set_pose failed: '+result.stdout)
            self.spin_until(lambda:self.settled(position,yaw),10)
            # Require a stable post-request sample, avoiding interpolation over a jump.
            initial=stamp_ns(self.observed.header.stamp)
            self.spin_until(lambda:self.settled(position,yaw) and stamp_ns(self.observed.header.stamp)>=initial+200000000,10)
            observed=self.observed;batch=self.observed_batch;query=Time.from_msg(observed.header.stamp)
            self.spin_until(lambda:self.buffer.can_transform('world','base_link',query),5)
            expected=expected_frames(position,yaw)
            per_pose=[]
            for target in expected:
                for source in expected:
                    if target==source:continue
                    t=self.buffer.lookup_transform(target,source,query)
                    ep,eq=relative(expected[target],expected[source]);d=tf_dict(t)
                    translation_error=math.dist(d['translation'],ep);rotation_error=quaternion_distance(d['quaternion_xyzw'],eq)
                    row={'pose_case':name,'target_frame':target,'source_frame':source,'query_stamp':stamp_dict(observed.header.stamp),'returned_stamp':stamp_dict(t.header.stamp),'observed_transform':d,'expected_translation':ep,'expected_quaternion_xyzw':eq,'translation_error_m':translation_error,'rotation_error_rad':rotation_error,'passed':translation_error<1e-8 and rotation_error<1e-7}
                    self.lookups.append(row);per_pose.append(row)
            self.pose_results.append({'name':name,'requested_position':position,'requested_quaternion_xyzw':q,'set_pose_command':cmd,'set_pose_response':result.stdout.strip(),'observed_model':tf_dict(observed),'observed_pose_batch':[tf_dict(t) for t in batch.transforms],'query_stamp':stamp_dict(observed.header.stamp),'clock_latest_at_query':stamp_dict(self.last_clock),'lookups':len(per_pose),'passed':all(r['passed'] for r in per_pose)})
            print(name,len(per_pose),'lookups',all(r['passed'] for r in per_pose),flush=True)
        # Stop producing TF, then drain listener/recorder callbacks before closing.
        self.publishing_complete=True
        drain_until=time.monotonic()+.3
        self.spin_until(lambda:time.monotonic()>=drain_until,2)

    def close(self):
        for handle in self.logs.values():handle.close()
        summary={'pose_tests':self.pose_results,'lookups':len(self.lookups),'passed_lookups':sum(r['passed'] for r in self.lookups),'all_passed':len(self.pose_results)==3 and all(r['passed'] for r in self.lookups),'static_send_count':self.static_send_count,'dynamic_send_count':self.dynamic_send_count,'first_clock':stamp_dict(self.first_clock) if self.first_clock else None,'last_clock':stamp_dict(self.last_clock) if self.last_clock else None,'offsets':OFFSETS,'tf_query_semantics':'lookup_transform(target, source, exact simulation Time): maps source coordinates into target coordinates; no Time(0) latest query used.'}
        (self.folder/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');(self.folder/'poses_testadas.json').write_text(json.dumps(self.pose_results,indent=2)+'\n');(self.folder/'lookups.json').write_text(json.dumps(self.lookups,indent=2)+'\n')
        with (self.folder/'lookups.csv').open('w',newline='') as h:
            writer=csv.DictWriter(h,fieldnames=['pose_case','target_frame','source_frame','stamp_sec','stamp_nanosec','x','y','z','qx','qy','qz','qw','translation_error_m','rotation_error_rad','passed']);writer.writeheader()
            for row in self.lookups:
                d=row['observed_transform'];writer.writerow({'pose_case':row['pose_case'],'target_frame':row['target_frame'],'source_frame':row['source_frame'],'stamp_sec':row['query_stamp']['sec'],'stamp_nanosec':row['query_stamp']['nanosec'],**dict(zip(['x','y','z'],d['translation'])),**dict(zip(['qx','qy','qz','qw'],d['quaternion_xyzw'])),'translation_error_m':row['translation_error_m'],'rotation_error_rad':row['rotation_error_rad'],'passed':row['passed']})

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--folder',required=True);args=parser.parse_args();rclpy.init();node=Experiment(Path(args.folder))
    try:node.run()
    finally:node.close();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
