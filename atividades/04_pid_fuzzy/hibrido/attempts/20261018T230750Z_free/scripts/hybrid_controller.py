#!/usr/bin/env python3
import argparse,json,math,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from pid_core import PID
from avoid_engine import AvoidFuzzy
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def ns(stamp):return stamp.sec*1000000000+stamp.nanosec
def safe(value):
    if isinstance(value,float) and not math.isfinite(value):return 'NaN' if math.isnan(value) else ('Infinity' if value>0 else '-Infinity')
    if isinstance(value,dict):return {k:safe(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):return [safe(v) for v in value]
    return value

class Hybrid(Node):
    def __init__(self,folder):
        super().__init__('turtlebot3_hybrid');self.folder=folder;self.cfg=json.loads((folder/'scenario.json').read_text());self.started=time.monotonic();self.clock=None;self.latest=None;self.received=None;self.first_odom=None;self.input_stamp=None;self.processed=None;self.scan=None;self.scan_received=None;self.first_scan=None;self.scan_seq=0;self.last_scan_stamp=None;self.injected=set();self.state='WAIT_SENSORS';self.mode='PID';self.mode_started=None;self.clear_started=None;self.turn_sign=None;self.turning=False;self.settle_started=None;self.terminal=None;self.terminal_clock=None;self.terminal_wall=None;self.done=False;self.command=(0.,0.)
        self.linear=PID(self.cfg['pid_linear']);self.angular=PID(self.cfg['pid_angular'],True);self.fuzzy=AvoidFuzzy(self.cfg['fuzzy_avoid'])
        self.files={name:(folder/name).open('w',buffering=1) for name in ['odom.jsonl','scans.jsonl','clock.jsonl','tf.jsonl','tf_static.jsonl','truth_ros.jsonl','encoders_ros.jsonl','commands.jsonl','hybrid_steps.jsonl','events.jsonl']}
        self.pub=self.create_publisher(Twist,'/mestrado_hybrid/cmd_vel',10)
        self.create_subscription(Odometry,'/mestrado_hybrid/odom',self.on_odom,200);self.create_subscription(LaserScan,'/mestrado_hybrid/scan',self.on_scan,100);self.create_subscription(Clock,'/clock',self.on_clock,200)
        self.create_subscription(String,'/mestrado_hybrid/ground_truth',lambda m:self.log('truth_ros.jsonl',json.loads(m.data)),200);self.create_subscription(String,'/mestrado_hybrid/encoders',lambda m:self.log('encoders_ros.jsonl',json.loads(m.data)),200)
        self.create_subscription(TFMessage,'/tf',lambda m:self.log('tf.jsonl',message_to_ordereddict(m)),200)
        qos=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE);self.create_subscription(TFMessage,'/tf_static',lambda m:self.log('tf_static.jsonl',message_to_ordereddict(m)),qos)
        self.create_timer(.02,self.tick)
    def log(self,name,row):self.files[name].write(json.dumps(safe(row),allow_nan=False)+'\n')
    def event(self,event,**data):self.log('events.jsonl',{'event':event,'monotonic':time.monotonic(),'clock_sim_s':self.clock,**data})
    def state_to(self,state):
        if state!=self.state:self.event('state_change',previous=self.state,state=state,mode=self.mode);self.state=state
    def publish(self,v,w,reason):
        self.command=(float(v),float(w));msg=Twist();msg.linear.x=float(v);msg.angular.z=float(w);self.pub.publish(msg)
        self.log('commands.jsonl',{'monotonic':time.monotonic(),'clock_sim_s':self.clock,'mode':self.mode,'state':self.state,'v':v,'w':w,'reason':reason,'odom_stamp_ns':None if self.latest is None else self.latest['stamp_ns'],'scan_stamp_ns':None if self.scan is None else self.scan['stamp_ns']})
    def finish(self,reason,trigger=None):
        if self.terminal:return
        self.terminal=reason;self.terminal_clock=self.clock;self.terminal_wall=time.monotonic();self.linear.reset();self.angular.reset();self.state_to(reason);self.event('terminal',reason=reason,trigger=trigger,last_accepted_odom=self.latest,last_scan_stamp_ns=None if self.scan is None else self.scan['stamp_ns']);self.publish(0.,0.,reason)
    def on_clock(self,msg):
        current=ns(msg.clock)*1e-9
        if self.clock is not None and current<self.clock:self.finish('CLOCK_RESET')
        self.clock=current;self.log('clock.jsonl',message_to_ordereddict(msg))
    def on_odom(self,msg):
        now=time.monotonic();stamp=ns(msg.header.stamp);row=message_to_ordereddict(msg);reason='accepted'
        if self.first_odom is None:self.first_odom=stamp
        drop=self.cfg.get('drop_odom_after_sim_s')
        if drop is not None and (stamp-self.first_odom)*1e-9>=drop:
            reason='injected_drop'
            if 'odom' not in self.injected:self.injected.add('odom');self.event('injected_odom_loss',received_stamp_ns=stamp,last_accepted_stamp_ns=None if self.latest is None else self.latest['stamp_ns'])
        p=msg.pose.pose.position;q=msg.pose.pose.orientation;vals=[p.x,p.y,p.z,q.x,q.y,q.z,q.w];norm=math.sqrt(sum(v*v for v in vals[3:]))
        if not all(math.isfinite(v) for v in vals) or not math.isfinite(norm) or abs(norm-1)>1e-6:reason='invalid_values'
        if msg.header.frame_id!='odom' or msg.child_frame_id!='base_link':reason='invalid_frames'
        if self.input_stamp is not None and stamp<=self.input_stamp:reason='nonincreasing_stamp'
        self.input_stamp=stamp
        if reason not in ['accepted','injected_drop']:self.finish('INVALID_ODOM',{'reason':reason,'stamp_ns':stamp})
        self.log('odom.jsonl',{**row,'received_monotonic':now,'accepted_for_control':reason=='accepted','acceptance_reason':reason})
        if reason=='accepted':self.latest={'stamp_ns':stamp,'t_sim':stamp*1e-9,'x':p.x,'y':p.y,'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))};self.received=now
    def on_scan(self,msg):
        now=time.monotonic();stamp=ns(msg.header.stamp);row=message_to_ordereddict(msg);scan_id='scan_%05d'%self.scan_seq;self.scan_seq+=1;reason='accepted'
        if self.first_scan is None:self.first_scan=stamp
        drop=self.cfg.get('drop_scan_after_sim_s')
        if drop is not None and (stamp-self.first_scan)*1e-9>=drop:
            reason='injected_drop'
            if 'scan' not in self.injected:self.injected.add('scan');self.event('injected_scan_loss',received_stamp_ns=stamp,last_accepted_stamp_ns=None if self.scan is None else self.scan['stamp_ns'])
        meta=[msg.angle_min,msg.angle_max,msg.angle_increment,msg.range_min,msg.range_max,msg.time_increment,msg.scan_time]
        if not all(math.isfinite(v) for v in meta) or msg.range_min<0 or msg.range_max<=msg.range_min or msg.angle_increment==0 or not msg.ranges or msg.header.frame_id!='lidar_link':reason='invalid_metadata'
        if self.last_scan_stamp is not None and stamp<=self.last_scan_stamp:reason='nonincreasing_stamp'
        self.last_scan_stamp=stamp
        sectors={};points=[]
        if reason=='accepted':
            bins={'front':[],'left':[],'right':[]};expected={key:0 for key in bins};invalid=0
            for index,r in enumerate(msg.ranges):
                theta=wrap(msg.angle_min+index*msg.angle_increment);deg=math.degrees(theta);keys=[]
                if abs(deg)<=25:keys.append('front')
                if 60<=deg<=120:keys.append('left')
                if -120<=deg<=-60:keys.append('right')
                for key in keys:expected[key]+=1
                if math.isfinite(r) and msg.range_min<=r<=msg.range_max:
                    distance=float(r);points.append({'index':index,'x':r*math.cos(theta)-.03,'y':r*math.sin(theta)})
                elif math.isinf(r) and r>0:distance=float(msg.range_max)
                else:invalid+=1;continue
                for key in keys:bins[key].append(distance)
            for key,values in bins.items():
                if len(values)<max(1,expected[key]*.5):reason='insufficient_sector_coverage'
                sectors[key]={'distance':min(values) if values else None,'valid_count':len(values),'expected_count':expected[key]}
            if reason=='accepted':self.scan={'scan_id':scan_id,'stamp_ns':stamp,'range_max':float(msg.range_max),'sectors':sectors,'points_base':points,'invalid_beam_count':invalid};self.scan_received=now
        if reason not in ['accepted','injected_drop']:self.finish('INVALID_SCAN',{'reason':reason,'stamp_ns':stamp})
        self.log('scans.jsonl',{**row,'scan_id':scan_id,'received_monotonic':now,'accepted_for_control':reason=='accepted','acceptance_reason':reason,'sector_metrics':sectors})
    def corridor(self,rho,alpha):
        c,s=math.cos(alpha),math.sin(alpha);blocked=[];min_lateral=None
        for p in self.scan['points_base']:
            along=c*p['x']+s*p['y'];lateral=-s*p['x']+c*p['y']
            if 0<along<rho:
                if min_lateral is None or abs(lateral)<min_lateral:min_lateral=abs(lateral)
                if abs(lateral)<self.cfg['corridor_half_width_m']:blocked.append(p['index'])
        range_covers_goal=rho+.03<=self.scan['range_max']
        return {'clear':range_covers_goal and not blocked,'range_covers_goal':range_covers_goal,'half_width_m':self.cfg['corridor_half_width_m'],'blocked_indices':blocked,'minimum_lateral_m':min_lateral}
    def switch(self,mode,t,reason,metrics):
        old=self.mode;self.mode=mode;self.mode_started=t;self.clear_started=None;self.linear.reset();self.angular.reset();self.turning=False
        if mode=='AVOID':self.turn_sign=1 if metrics['left']>=metrics['right'] else -1
        self.event('mode_change',previous=old,mode=mode,t_sim=t,reason=reason,scan_id=self.scan['scan_id'],scan_stamp_ns=self.scan['stamp_ns'],turn_sign=self.turn_sign,metrics=metrics,pid_reset=True)
    def tick(self):
        now=time.monotonic()
        if self.terminal:
            self.publish(0.,0.,'terminal_hold')
            if (self.clock is not None and self.terminal_clock is not None and self.clock-self.terminal_clock>=self.cfg['terminal_hold_s']) or now-self.terminal_wall>4:self.done=True
            return
        if now-self.started>self.cfg['wall_timeout_s']:self.finish('WALL_TIMEOUT');return
        for label,value,received,wall_limit,sim_limit in [('odom',self.latest,self.received,self.cfg['odom_stale_wall_s'],self.cfg['odom_stale_sim_s']),('scan',self.scan,self.scan_received,self.cfg['scan_stale_wall_s'],self.cfg['scan_stale_sim_s'])]:
            if value is not None:
                age=now-received
                if age>wall_limit:self.finish(label.upper()+'_STALE',{'clock':'monotonic_wall','age_s':age});return
                if self.clock is not None and self.clock-value['stamp_ns']*1e-9>sim_limit:self.finish(label.upper()+'_STALE',{'clock':'simulation','age_s':self.clock-value['stamp_ns']*1e-9});return
        if self.latest is None or self.scan is None or self.clock is None:self.state_to('WAIT_SENSORS');self.publish(0.,0.,'missing_sensor_or_clock');return
        if self.clock-self.first_odom*1e-9>=self.cfg['sim_timeout_s']:self.finish('TIMEOUT');return
        elapsed=(self.latest['stamp_ns']-self.first_odom)*1e-9
        if elapsed<self.cfg['warmup_s']:self.processed=self.latest['stamp_ns'];self.state_to('WARMUP');self.publish(0.,0.,'warmup');return
        if self.processed==self.latest['stamp_ns']:self.publish(*self.command,'hold_same_odom');return
        pose=self.latest;stamp=pose['stamp_ns']
        if self.processed is None:self.processed=stamp;self.publish(0.,0.,'initialize_dt');return
        previous=self.processed;dt=(stamp-previous)*1e-9;self.processed=stamp
        if dt<=0 or dt>self.cfg['max_control_dt_s']:self.finish('INVALID_DT');return
        dx=self.cfg['target_odom_xy'][0]-pose['x'];dy=self.cfg['target_odom_xy'][1]-pose['y'];rho=math.hypot(dx,dy);alpha=wrap(math.atan2(dy,dx)-pose['yaw']);sectors={key:value['distance'] for key,value in self.scan['sectors'].items()};corridor=self.corridor(rho,alpha)
        base={'stamp_ns':stamp,'t_sim':pose['t_sim'],'odom':pose,'dt_origin_stamp_ns':previous,'dt':dt,'rho':rho,'alpha':alpha,'scan_id':self.scan['scan_id'],'scan_stamp_ns':self.scan['stamp_ns'],'scan_sectors':sectors,'sector_metrics':self.scan['sectors'],'corridor':corridor,'scan_age_wall_s':now-self.scan_received,'scan_age_sim_s':self.clock-self.scan['stamp_ns']*1e-9}
        if rho<=self.cfg['rho_tolerance_m']:
            if self.settle_started is None:self.settle_started=pose['t_sim'];self.linear.reset();self.angular.reset()
            self.state_to('SETTLING');self.publish(0.,0.,'inside_goal_tolerance');self.log('hybrid_steps.jsonl',{**base,'mode':self.mode,'state':self.state,'turn_sign':self.turn_sign,'v':0.,'w':0.,'linear':None,'angular':None,'fuzzy':None})
            if pose['t_sim']-self.settle_started>=self.cfg['settle_s']:self.finish('ARRIVED')
            return
        if self.settle_started is not None:self.settle_started=None;self.linear.reset();self.angular.reset()
        emergency=sectors['front']<self.cfg['emergency_front_m']
        if self.mode=='PID' and (emergency or (sectors['front']<self.cfg['avoid_enter_front_m'] and not corridor['clear'])):
            self.switch('AVOID',pose['t_sim'],'front_and_blocked_corridor' if not emergency else 'emergency_front',{**sectors,'corridor':corridor})
        elif self.mode=='AVOID':
            safe_exit=sectors['front']>self.cfg['avoid_exit_front_m'] and corridor['clear']
            if safe_exit:
                if self.clear_started is None:self.clear_started=pose['t_sim']
            else:self.clear_started=None
            if self.clear_started is not None and pose['t_sim']-self.clear_started>=self.cfg['clear_hold_s'] and pose['t_sim']-self.mode_started>=self.cfg['avoid_min_s']:
                self.switch('PID',pose['t_sim'],'front_clear_and_goal_corridor_clear',{**sectors,'corridor':corridor,'clear_duration_s':pose['t_sim']-self.clear_started,'avoid_duration_s':pose['t_sim']-self.mode_started})
        linear=angular=fuzzy=None
        if self.mode=='PID':
            if self.turning and abs(alpha)<self.cfg['turn_release_rad']:self.turning=False
            elif not self.turning and abs(alpha)>self.cfg['turn_enter_rad']:self.turning=True
            self.state_to('PID_ALIGN' if self.turning else 'PID_APPROACH');linear=self.linear.update(rho,dt,not self.turning);angular=self.angular.update(alpha,dt,True);v,w=linear['output'],angular['output']
        else:
            side=sectors['right'] if self.turn_sign==1 else sectors['left']
            try:fuzzy=self.fuzzy.infer(sectors['front'],side)
            except (ValueError,ArithmeticError) as error:self.finish('FUZZY_ERROR',{'error':str(error)});return
            v=fuzzy['linear']['defuzzified'];w=self.turn_sign*fuzzy['angular']['defuzzified'];self.state_to('AVOID_FUZZY')
            if emergency:v=0.;w=self.turn_sign*self.cfg['emergency_w_rad_s'];self.state_to('AVOID_EMERGENCY')
        self.publish(v,w,'hybrid_new_odom');self.log('hybrid_steps.jsonl',{**base,'mode':self.mode,'state':self.state,'turn_sign':self.turn_sign,'emergency_override':emergency and self.mode=='AVOID','v':v,'w':w,'linear':linear,'angular':angular,'fuzzy':fuzzy})
    def close(self):
        self.publish(0.,0.,'shutdown');(self.folder/'controller_summary.json').write_text(json.dumps({'terminal':self.terminal,'terminal_clock':self.terminal_clock,'finished_clock':self.clock,'last_accepted_odom':self.latest,'wall_elapsed_s':time.monotonic()-self.started},indent=2)+'\n')
        for handle in self.files.values():handle.close()
def main():
    p=argparse.ArgumentParser();p.add_argument('--folder',type=Path,required=True);a=p.parse_args();rclpy.init();node=Hybrid(a.folder)
    try:
        while rclpy.ok() and not node.done:rclpy.spin_once(node,timeout_sec=.05)
    finally:node.close();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
