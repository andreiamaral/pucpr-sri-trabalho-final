#!/usr/bin/env python3
import argparse,csv,json,math,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict

def wrap(value):return math.atan2(math.sin(value),math.cos(value))
def ns(stamp):return stamp.sec*1000000000+stamp.nanosec
def clip(x,a,b):return max(a,min(b,x))
def safe_json(value):
    if isinstance(value,float) and not math.isfinite(value):return 'NaN' if math.isnan(value) else ('Infinity' if value>0 else '-Infinity')
    if isinstance(value,dict):return {k:safe_json(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [safe_json(v) for v in value]
    return value

from fuzzy_engine import FuzzySystem

class Controller(Node):
    def __init__(self,folder):
        super().__init__('turtlebot3_position_fuzzy');self.folder=folder;self.cfg=json.loads((folder/'scenario.json').read_text());self.started=time.monotonic();self.clock=None;self.clock_started=None;self.latest=None;self.last_received=None;self.last_input_stamp=None;self.processed_stamp=None;self.first_odom=None;self.last_step=None;self.turning=False;self.state='WAIT_ODOM';self.settle_started=None;self.terminal=None;self.terminal_clock=None;self.terminal_wall=None;self.done=False;self.command=(0.,0.);self.loss_injected=False
        self.linear=FuzzySystem(self.cfg['fuzzy_linear']);self.angular=FuzzySystem(self.cfg['fuzzy_angular'])
        self.nan_injected=False
        names=['odom.jsonl','clock.jsonl','tf.jsonl','tf_static.jsonl','truth_ros.jsonl','encoders_ros.jsonl','commands.jsonl','fuzzy_steps.jsonl','events.jsonl']
        self.files={name:(folder/name).open('w',buffering=1) for name in names}
        self.pub=self.create_publisher(Twist,'/mestrado_fuzzy/cmd_vel',10)
        self.create_subscription(Odometry,'/mestrado_fuzzy/odom',self.on_odom,200)
        self.create_subscription(Clock,'/clock',self.on_clock,200)
        self.create_subscription(String,'/mestrado_fuzzy/ground_truth',lambda m:self.log('truth_ros.jsonl',json.loads(m.data)),200)
        self.create_subscription(String,'/mestrado_fuzzy/encoders',lambda m:self.log('encoders_ros.jsonl',json.loads(m.data)),200)
        self.create_subscription(TFMessage,'/tf',lambda m:self.log('tf.jsonl',message_to_ordereddict(m)),200)
        sq=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage,'/tf_static',lambda m:self.log('tf_static.jsonl',message_to_ordereddict(m)),sq)
        self.create_timer(.02,self.tick)
    def log(self,name,row):self.files[name].write(json.dumps(safe_json(row),allow_nan=False)+'\n')
    def event(self,name,**fields):self.log('events.jsonl',{'event':name,'monotonic':time.monotonic(),'clock_sim_s':self.clock,**fields})
    def set_state(self,value):
        if self.state!=value:self.event('state_change',previous=self.state,state=value);self.state=value
    def on_clock(self,msg):
        self.log('clock.jsonl',message_to_ordereddict(msg));current=ns(msg.clock)*1e-9
        if self.clock is not None and current<self.clock:self.finish('CLOCK_RESET')
        self.clock=current
        if self.clock_started is None:self.clock_started=current
    def on_odom(self,msg):
        now=time.monotonic();stamp=ns(msg.header.stamp);row=message_to_ordereddict(msg);reason='accepted'
        if self.first_odom is None:self.first_odom=stamp
        injection=self.cfg.get('drop_odom_after_sim_s')
        if injection is not None and (stamp-self.first_odom)*1e-9>=injection:
            reason='injected_drop'
            if not self.loss_injected:self.loss_injected=True;self.event('injected_odom_loss',received_stamp_ns=stamp,last_accepted_stamp_ns=self.latest['stamp_ns'] if self.latest else None,injection='ignore incoming odom in controller; publisher remains active')
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        control_x=p.x
        nan_after=self.cfg.get('inject_nan_after_sim_s')
        if nan_after is not None and not self.nan_injected and (stamp-self.first_odom)*1e-9>=nan_after:
            control_x=float('nan');self.nan_injected=True
            self.event('injected_nan',received_stamp_ns=stamp,original_x=p.x,injected_control_x=control_x,injection='one controller-local x copy; original ROS odometry preserved')
        values=[control_x,p.y,p.z,q.x,q.y,q.z,q.w]
        if not all(math.isfinite(v) for v in values):reason='nonfinite'
        if msg.header.frame_id!='odom' or msg.child_frame_id!='base_link':reason='invalid_frames'
        if self.last_input_stamp is not None and stamp<=self.last_input_stamp:reason='nonincreasing_stamp'
        self.last_input_stamp=stamp
        quaternion_norm=math.sqrt(sum(v*v for v in [q.x,q.y,q.z,q.w]))
        if not math.isfinite(quaternion_norm) or abs(quaternion_norm-1.)>1e-6:reason='invalid_quaternion'
        if reason not in ['accepted','injected_drop']:self.finish('INVALID_ODOM',{'validation_reason':reason,'received_stamp_ns':stamp})
        row.update(received_monotonic=now,accepted_for_control=reason=='accepted',acceptance_reason=reason,quaternion_norm=quaternion_norm,control_input={'x':control_x,'y':p.y})
        self.log('odom.jsonl',row)
        if reason=='accepted':
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));self.latest={'stamp_ns':stamp,'t_sim':stamp*1e-9,'x':control_x,'y':p.y,'yaw':yaw};self.last_received=now
    def publish(self,v,w,reason):
        self.command=(v,w);msg=Twist();msg.linear.x=float(v);msg.angular.z=float(w);self.pub.publish(msg)
        self.log('commands.jsonl',{'monotonic':time.monotonic(),'clock_sim_s':self.clock,'state':self.state,'reason':reason,'odom_stamp_ns':self.latest['stamp_ns'] if self.latest else None,'odom_age_wall_s':None if self.last_received is None else time.monotonic()-self.last_received,'v':v,'w':w})
    def finish(self,reason,trigger=None):
        if self.terminal is None:
            self.terminal=reason;self.terminal_clock=self.clock;self.terminal_wall=time.monotonic();self.linear.reset();self.angular.reset();self.set_state(reason);self.event('terminal',reason=reason,trigger=trigger,last_accepted_odom=self.latest);self.publish(0.,0.,reason)
    def tick(self):
        now=time.monotonic()
        if self.terminal:
            self.publish(0.,0.,'terminal_hold')
            elapsed_sim=0. if self.clock is None or self.terminal_clock is None else self.clock-self.terminal_clock
            if elapsed_sim>=self.cfg['terminal_hold_s'] or now-self.terminal_wall>4:self.done=True
            return
        if now-self.started>self.cfg['wall_timeout_s']:self.finish('WALL_TIMEOUT');return
        if self.latest is None:self.set_state('WAIT_ODOM');self.publish(0.,0.,'no_odom');return
        age=now-self.last_received
        if age>self.cfg['odom_stale_wall_s']:self.finish('ODOM_STALE',{'clock':'monotonic_wall','age_s':age});return
        elapsed=(self.latest['stamp_ns']-self.first_odom)*1e-9
        if self.clock is not None and self.clock-self.latest['t_sim']>self.cfg['odom_stale_sim_s']:self.finish('ODOM_STALE',{'clock':'webots_simulation','age_s':self.clock-self.latest['t_sim']});return
        if self.clock is not None and self.clock-self.first_odom*1e-9>=self.cfg['sim_timeout_s']:self.finish('TIMEOUT');return
        if elapsed<self.cfg['warmup_s']:self.processed_stamp=self.latest['stamp_ns'];self.set_state('WARMUP');self.publish(0.,0.,'warmup');return
        if self.processed_stamp==self.latest['stamp_ns']:self.publish(*self.command,'hold_same_odom');return
        pose=self.latest;stamp=pose['stamp_ns']
        if self.processed_stamp is None:self.processed_stamp=stamp;self.publish(0.,0.,'initialize_control_timestamp');return
        dt_origin_stamp_ns=self.processed_stamp;dt=(stamp-self.processed_stamp)*1e-9
        self.processed_stamp=stamp
        if dt<=0 or dt>self.cfg['max_control_dt_s']:self.finish('INVALID_DT');return
        dx=self.cfg['target_odom_xy'][0]-pose['x'];dy=self.cfg['target_odom_xy'][1]-pose['y'];rho=math.hypot(dx,dy);alpha=wrap(math.atan2(dy,dx)-pose['yaw'])
        if rho<=self.cfg['rho_tolerance_m']:
            if self.settle_started is None:self.settle_started=pose['t_sim'];self.linear.reset();self.angular.reset()
            self.set_state('SETTLING');self.publish(0.,0.,'inside_goal_tolerance');self.log('fuzzy_steps.jsonl',{'stamp_ns':stamp,'t_sim':pose['t_sim'],'odom':pose,'dt_origin_stamp_ns':dt_origin_stamp_ns,'dt':dt,'rho':rho,'alpha':alpha,'state':self.state,'v':0.,'w':0.,'linear':None,'angular':None})
            if pose['t_sim']-self.settle_started>=self.cfg['settle_s']:self.finish('ARRIVED')
            return
        if self.settle_started is not None:self.settle_started=None;self.linear.reset();self.angular.reset()
        if self.turning and abs(alpha)<self.cfg['turn_release_rad']:self.turning=False
        elif not self.turning and abs(alpha)>self.cfg['turn_enter_rad']:self.turning=True
        self.set_state('ALIGN' if self.turning else 'APPROACH')
        try:linear=self.linear.update(rho,dt,not self.turning);angular=self.angular.update(alpha,dt,True)
        except (ValueError,ArithmeticError) as error:self.finish('FUZZY_ERROR',{'message':str(error)});return
        v,w=linear['output'],angular['output'];self.publish(v,w,'fuzzy_new_odom')
        self.log('fuzzy_steps.jsonl',{'stamp_ns':stamp,'t_sim':pose['t_sim'],'odom':pose,'dt_origin_stamp_ns':dt_origin_stamp_ns,'dt':dt,'rho':rho,'alpha':alpha,'state':self.state,'v':v,'w':w,'linear':linear,'angular':angular})
    def close(self):
        self.publish(0.,0.,'shutdown');summary={'terminal':self.terminal,'last_accepted_odom':self.latest,'terminal_clock':self.terminal_clock,'finished_clock':self.clock,'wall_elapsed_s':time.monotonic()-self.started,'loss_injected':self.loss_injected}
        (self.folder/'controller_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        for handle in self.files.values():handle.close()

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--folder',type=Path,required=True);args=parser.parse_args();rclpy.init();node=Controller(args.folder)
    try:
        while rclpy.ok() and not node.done:rclpy.spin_once(node,timeout_sec=.05)
    finally:node.close();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
