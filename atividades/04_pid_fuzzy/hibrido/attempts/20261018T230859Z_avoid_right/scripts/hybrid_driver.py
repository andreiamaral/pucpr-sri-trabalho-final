"""Native Webots sensor adapter, wheel-encoder odometry, and synchronized ROS TF."""
import json
import math
import os
from pathlib import Path
import time
import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

RADIUS=.033
SEPARATION_NOMINAL=.16
SEPARATION_EFFECTIVE=.16*1.112
LIDAR_OFFSET=[-.03,0.0,.173]
SAMPLE_MS=100

def stamp_at(ns):
    from builtin_interfaces.msg import Time
    stamp=Time();stamp.sec,stamp.nanosec=divmod(ns,1000000000);return stamp

class OdomDriver:
    def init(self,webots_node,properties):
        rclpy.init(args=None);self.node=rclpy.create_node('burger_encoder_sensor_adapter');self.robot=webots_node.robot
        self.body=self.robot.getSelf();self.dt_ms=int(self.robot.getBasicTimeStep());self.body.enableContactPointsTracking(self.dt_ms,True)
        self.left=self.robot.getDevice('left wheel motor');self.right=self.robot.getDevice('right wheel motor')
        self.enc_left=self.robot.getDevice('left wheel sensor');self.enc_right=self.robot.getDevice('right wheel sensor')
        for motor in (self.left,self.right):motor.setPosition(float('inf'));motor.setVelocity(0.0)
        for encoder in (self.enc_left,self.enc_right):encoder.enable(self.dt_ms)
        self.lidar=self.robot.getDevice('LDS-01');self.lidar.enable(SAMPLE_MS)
        self.enable_ns=round(self.robot.getTime()*1e9);self.next_scan_ns=self.enable_ns+SAMPLE_MS*1000000
        self.v=self.w=0.;self.last_cmd=None;self.prev=None;self.origin=None;self.x=self.y=self.yaw=0.;self.scan_sequence=0
        self.node.create_subscription(Twist,'/mestrado_hybrid/cmd_vel',self.command,1)
        self.clockpub=self.node.create_publisher(Clock,'/clock',20)
        self.odompub=self.node.create_publisher(Odometry,'/mestrado_hybrid/odom',50)
        self.scanpub=self.node.create_publisher(LaserScan,'/mestrado_hybrid/scan',10)
        self.truthpub=self.node.create_publisher(String,'/mestrado_hybrid/ground_truth',100)
        self.encoderpub=self.node.create_publisher(String,'/mestrado_hybrid/encoders',100)
        self.tfb=TransformBroadcaster(self.node);self.static=StaticTransformBroadcaster(self.node)
        fixed=TransformStamped();fixed.header.frame_id='base_link';fixed.child_frame_id='lidar_link';fixed.header.stamp=stamp_at(self.enable_ns)
        fixed.transform.translation.x,fixed.transform.translation.y,fixed.transform.translation.z=LIDAR_OFFSET;fixed.transform.rotation.w=1.
        self.static.sendTransform(fixed)
        self.folder=Path(os.environ['MESTRADO_HYBRID_RUN']);self.sensor_file=(self.folder/'sensor_acquisitions.jsonl').open('w',buffering=1)
        self.encoder_file=(self.folder/'encoders_native.jsonl').open('w',buffering=1);self.truth_file=(self.folder/'truth_native.jsonl').open('w',buffering=1)
        config={'adapter':'native Webots getRangeImage -> ROS LaserScan; no geometry-generated ranges','enable_sim_ns':self.enable_ns,'basic_time_step_ms':self.dt_ms,'sampling_period_ms':self.lidar.getSamplingPeriod(),'horizontal_resolution':self.lidar.getHorizontalResolution(),'number_of_layers':self.lidar.getNumberOfLayers(),'field_of_view_rad':self.lidar.getFov(),'range_min_m':self.lidar.getMinRange(),'range_max_m':self.lidar.getMaxRange(),'time_increment_s':0,'scan_time_s':SAMPLE_MS/1000,'angular_geometry':'native Webots fixed LiDAR pixel centers: increment=-FOV/N; min=FOV/2+increment/2','angular_source':'https://raw.githubusercontent.com/cyberbotics/webots/R2025a/src/webots/nodes/WbLidar.cpp','base_to_lidar_xyz':LIDAR_OFFSET,'base_to_lidar_quaternion_xyzw':[0,0,0,1],'wheel_radius_m':RADIUS,'wheel_separation_nominal_m':SEPARATION_NOMINAL,'wheel_separation_effective_m':SEPARATION_EFFECTIVE,'odometry_source':'measured wheel PositionSensors; exact differential-drive arc integration','odometry_covariance':'not estimated; ROS arrays remain zero placeholders','noise':0}
        (self.folder/'sensor_config.json').write_text(json.dumps(config,indent=2)+'\n')

    def command(self,msg):self.v,self.w=float(msg.linear.x),float(msg.angular.z);self.last_cmd=time.monotonic()

    def step(self):
        rclpy.spin_once(self.node,timeout_sec=0)
        t=self.robot.getTime();ns=round(t*1e9);stamp=stamp_at(ns);clock=Clock();clock.clock=stamp;self.clockpub.publish(clock)
        age=None if self.last_cmd is None else time.monotonic()-self.last_cmd
        v,w=(self.v,self.w) if age is not None and age<.5 else (0.,0.)
        wl=(v-.5*SEPARATION_NOMINAL*w)/RADIUS;wr=(v+.5*SEPARATION_NOMINAL*w)/RADIUS
        self.left.setVelocity(wl);self.right.setVelocity(wr)
        position=self.body.getPosition();orientation=self.body.getOrientation();velocity=self.body.getVelocity();truth_yaw=math.atan2(orientation[3],orientation[0])
        el,er=self.enc_left.getValue(),self.enc_right.getValue()
        if not math.isfinite(el) or not math.isfinite(er):
            self.left.setVelocity(0.0);self.right.setVelocity(0.0)
            self.sensor_file.write(json.dumps({'error':'nonfinite_encoder','stamp_ns':ns})+'\n')
            raise RuntimeError('Nonfinite encoder measurement; motors stopped')
        dl=dr=ds=dtheta=dt=0.
        if self.prev is None:
            self.origin={'stamp_ns':ns,'t_sim':t,'initial_encoder_left_rad':el,'initial_encoder_right_rad':er,'truth_world_position':position,'truth_world_orientation_matrix':orientation,'truth_world_yaw':truth_yaw,'definition':'odom=(0,0,0 yaw) at first valid encoder pair. World-to-odom alignment for evaluation uses this initial XY/yaw only; truth does not update odometry.'}
            (self.folder/'odom_origin.json').write_text(json.dumps(self.origin,indent=2)+'\n')
        else:
            previous_ns,pl,pr=self.prev;dt=(ns-previous_ns)*1e-9
            if dt<=0:
                self.left.setVelocity(0.0);self.right.setVelocity(0.0)
                self.sensor_file.write(json.dumps({'error':'nonincreasing_simulation_clock','stamp_ns':ns,'previous_ns':previous_ns})+'\n')
                raise RuntimeError('Nonincreasing simulation clock; motors stopped')
            dl=(el-pl)*RADIUS;dr=(er-pr)*RADIUS;ds=(dl+dr)/2;dtheta=(dr-dl)/SEPARATION_EFFECTIVE
            if abs(dtheta)>1e-12:localx=ds*math.sin(dtheta)/dtheta;localy=ds*2*math.sin(dtheta/2)**2/dtheta
            else:localx,localy=ds,0.
            self.x+=math.cos(self.yaw)*localx-math.sin(self.yaw)*localy
            self.y+=math.sin(self.yaw)*localx+math.cos(self.yaw)*localy
            self.yaw+=dtheta
        self.prev=(ns,el,er)
        odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='odom';odom.child_frame_id='base_link'
        odom.pose.pose.position.x,odom.pose.pose.position.y=self.x,self.y
        odom.pose.pose.orientation.z,odom.pose.pose.orientation.w=math.sin(self.yaw/2),math.cos(self.yaw/2)
        odom.twist.twist.linear.x=ds/dt if dt else 0.;odom.twist.twist.angular.z=dtheta/dt if dt else 0.;self.odompub.publish(odom)
        transform=TransformStamped();transform.header=odom.header;transform.child_frame_id='base_link';transform.transform.translation.x=self.x;transform.transform.translation.y=self.y;transform.transform.rotation=odom.pose.pose.orientation;self.tfb.sendTransform(transform)
        enc={'stamp_ns':ns,'t_sim':t,'left_rad':el,'right_rad':er,'dt_s':dt,'dl_m':dl,'dr_m':dr,'ds_m':ds,'dtheta_rad':dtheta,'odom_x':self.x,'odom_y':self.y,'odom_yaw':self.yaw}
        self.encoder_file.write(json.dumps(enc,allow_nan=False)+'\n')
        self.encoderpub.publish(String(data=json.dumps(enc,allow_nan=False)))
        contacts=[{'point':list(c.point),'node_id':c.node_id} for c in self.body.getContactPoints(True)]
        truth={'stamp_ns':ns,'t_sim':t,'position':position,'orientation_matrix':orientation,'velocity_world':velocity,'x':position[0],'y':position[1],'yaw':truth_yaw,'actual_v':velocity[0]*math.cos(truth_yaw)+velocity[1]*math.sin(truth_yaw),'actual_w':velocity[5],'applied_v':v,'applied_w':w,'wheel_left_rad_s':wl,'wheel_right_rad_s':wr,'contacts':contacts,'contact_total_count':len(contacts),'contact_obstacle_count':sum(c['point'][2]>.025 for c in contacts)}
        self.truth_file.write(json.dumps(truth,allow_nan=False)+'\n')
        self.truthpub.publish(String(data=json.dumps(truth,allow_nan=False)))
        # Webots fixed Lidar renders one instantaneous image every sampling period.
        # Publish exactly once for that scheduled acquisition, not on every robot step.
        if ns>=self.next_scan_ns:
            if ns!=self.next_scan_ns:raise RuntimeError(f'LiDAR sample phase mismatch: actual={ns}, expected={self.next_scan_ns}')
            ranges=list(self.lidar.getRangeImage());n=self.lidar.getHorizontalResolution();fov=self.lidar.getFov()
            if len(ranges)!=n:raise RuntimeError('Unexpected native range-image shape')
            scan=LaserScan();scan.header.stamp=stamp;scan.header.frame_id='lidar_link';scan.angle_increment=float(-fov/n);scan.angle_min=float(fov/2-fov/(2*n));scan.angle_max=float(-fov/2+fov/(2*n));scan.time_increment=0.;scan.scan_time=SAMPLE_MS/1000.;scan.range_min=float(self.lidar.getMinRange());scan.range_max=float(self.lidar.getMaxRange());scan.ranges=ranges;self.scanpub.publish(scan)
            self.sensor_file.write(json.dumps({'acquisition_index':self.scan_sequence,'stamp_ns':ns,'scheduled_acquisition_ns':self.next_scan_ns,'native_range_count':len(ranges),'lidar_sampling_period_ms':self.lidar.getSamplingPeriod()},allow_nan=False)+'\n')
            self.scan_sequence+=1;self.next_scan_ns+=SAMPLE_MS*1000000
