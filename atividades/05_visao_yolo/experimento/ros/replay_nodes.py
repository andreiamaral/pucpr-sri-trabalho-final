"""Real ROS 2 image -> GPU detector -> Detection2DArray replay experiment.

The dataset replay is not a physical camera. No 3D pose is estimated.
"""
from pathlib import Path
import argparse,hashlib,json,math,time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray,Detection2D,ObjectHypothesisWithPose
from cv_bridge import CvBridge

PREFIX='/mestrado_objetos'
FRAME='dataset_camera_optical_frame'
def digest(data):return hashlib.sha256(data).hexdigest()
def stamp(h):return h.stamp.sec*1000000000+h.stamp.nanosec
def header(h):return {'stamp_ns':stamp(h),'frame_id':h.frame_id}
def write_json(p,value):p.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
def bounds(msg):
    return [{'id':d.id,'class_id':d.results[0].hypothesis.class_id,'score':d.results[0].hypothesis.score,
        'xyxy':[d.bbox.center.position.x-d.bbox.size_x/2,d.bbox.center.position.y-d.bbox.size_y/2,d.bbox.center.position.x+d.bbox.size_x/2,d.bbox.center.position.y+d.bbox.size_y/2]}
        for d in msg.detections]

class Base(Node):
    def __init__(self,role,args):
        super().__init__('objetos_'+role);self.args=args;self.root=Path(args.root).resolve();self.out=Path(args.out).resolve();self.selection=json.loads(Path(args.selection).read_text());self.done=False;self.started=time.monotonic();self.bridge=CvBridge();self.role=role
        self.logfile=(self.out/(role+'.jsonl')).open('w',buffering=1,encoding='utf-8')
    def record(self,**v):self.logfile.write(json.dumps({'monotonic':time.monotonic(),**v},ensure_ascii=False,allow_nan=False)+'\n')
    def close(self):self.logfile.close();self.destroy_node()

class Publisher(Base):
    def __init__(self,args):
        super().__init__('publisher',args);self.pub=self.create_publisher(Image,PREFIX+'/image_raw',10);self.ack=self.create_subscription(String,PREFIX+'/status',self.on_ack,10);self.index=0;self.pending=None;self.sent_at=None;self.completed_at=None;self.rows=[];self.create_timer(.05,self.tick)
    def on_ack(self,msg):
        data=json.loads(msg.data)
        if self.pending==data['stamp_ns']:
            self.record(event='ack',**data);self.pending=None;self.index+=1
    def tick(self):
        now=time.monotonic()
        if now-self.started>150:raise RuntimeError('Publisher wall timeout')
        count=len(self.selection['images'])+1
        if self.index>=count:
            if self.completed_at is None:self.completed_at=now;write_json(self.out/'published.json',self.rows)
            if now-self.completed_at>2:self.done=True
            return
        if self.pending is not None:
            if now-self.sent_at>20:raise RuntimeError('No detector status for sent frame')
            return
        if self.pub.get_subscription_count()<2:return
        item=self.selection['images'][min(self.index,len(self.selection['images'])-1)]
        source=self.root/item['path'];raw=source.read_bytes()
        if digest(raw)!=item['sha256']:raise RuntimeError('Source hash changed')
        image=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
        if image is None:raise RuntimeError('Cannot decode selected image')
        msg=self.bridge.cv2_to_imgmsg(image,encoding='bgr8');msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id=FRAME
        invalid=self.index==len(self.selection['images'])
        if invalid:msg.encoding='invalid_test_encoding'
        key=stamp(msg.header);row={'index':self.index,'source':item['path'],'source_sha256':item['sha256'],'pixel_sha256':digest(image.tobytes()),'width':msg.width,'height':msg.height,'encoding':msg.encoding,'stamp_ns':key,'frame_id':FRAME,'invalid_test':invalid}
        self.pending=key;self.sent_at=now;self.rows.append(row);self.record(event='publish',**row);self.pub.publish(msg)

class Detector(Base):
    def __init__(self,args):
        super().__init__('detector',args)
        import torch
        from ultralytics import YOLO
        self.torch=torch;self.model=YOLO(args.model);self.model.predict(np.zeros((416,416,3),np.uint8),imgsz=416,device=0,conf=.25,iou=.7,max_det=300,rect=False,half=False,verbose=False)
        self.device=str(next(self.model.model.parameters()).device)
        if not self.device.startswith('cuda'):raise RuntimeError('Detector must execute on CUDA')
        self.record(event='ready',model_sha256=digest(Path(args.model).read_bytes()),device=self.device,gpu=torch.cuda.get_device_name(0),classes=self.model.names,parameters={'imgsz':416,'confidence':.25,'nms_iou':.7,'max_det':300,'rect':False,'half':False})
        self.detpub=self.create_publisher(Detection2DArray,PREFIX+'/detections',10);self.imgpub=self.create_publisher(Image,PREFIX+'/annotated',10);self.statuspub=self.create_publisher(String,PREFIX+'/status',10);self.sub=self.create_subscription(Image,PREFIX+'/image_raw',self.on_image,10)
        self.last=None;self.count=0;self.create_timer(.1,self.tick)
    def tick(self):
        if time.monotonic()-self.started>150:raise RuntimeError('Detector wall timeout')
        if self.count==len(self.selection['images'])+1 and self.last and time.monotonic()-self.last>2:self.done=True
    def on_image(self,msg):
        self.last=time.monotonic();self.count+=1;key=stamp(msg.header);start=time.monotonic()
        try:
            if msg.encoding!='bgr8':raise ValueError('Unsupported image encoding: '+msg.encoding)
            if msg.width<=0 or msg.height<=0 or msg.step!=msg.width*3 or len(msg.data)!=msg.height*msg.step:raise ValueError('Invalid image dimensions or payload')
            img=self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            self.torch.cuda.synchronize();t0=time.perf_counter()
            result=self.model.predict(img,imgsz=416,device=0,conf=.25,iou=.7,max_det=300,rect=False,half=False,verbose=False)[0]
            self.torch.cuda.synchronize();elapsed=time.perf_counter()-t0
            output=Detection2DArray();output.header=msg.header
            for i,b in enumerate(result.boxes.data.detach().cpu().tolist()):
                x1,y1,x2,y2,score,cls=b
                if not all(math.isfinite(x) for x in b):raise ValueError('Nonfinite model detection')
                d=Detection2D();d.header=msg.header;d.id=f'{key}:{i}';d.bbox.center.position.x=(x1+x2)/2;d.bbox.center.position.y=(y1+y2)/2;d.bbox.size_x=max(0.,x2-x1);d.bbox.size_y=max(0.,y2-y1)
                result_msg=ObjectHypothesisWithPose();result_msg.hypothesis.class_id=str(int(cls));result_msg.hypothesis.score=score;d.results=[result_msg];output.detections.append(d)
            annotated=result.plot();image_msg=self.bridge.cv2_to_imgmsg(annotated,encoding='bgr8');image_msg.header=msg.header
            cv2.imwrite(str(self.out/f'annotated_{self.count:02d}.jpg'),annotated)
            self.detpub.publish(output);self.imgpub.publish(image_msg)
            row={'status':'ok','stamp_ns':key,'frame_id':msg.header.frame_id,'width':msg.width,'height':msg.height,'input_pixel_sha256':digest(img.tobytes()),'detections':bounds(output),'predict_synchronized_wall_s':elapsed,'callback_wall_s':time.monotonic()-start,'model_device':self.device}
        except (ValueError,RuntimeError) as e:
            row={'status':'error','stamp_ns':key,'frame_id':msg.header.frame_id,'error_type':type(e).__name__,'error':str(e),'callback_wall_s':time.monotonic()-start}
        self.record(event='result',**row);self.statuspub.publish(String(data=json.dumps(row,allow_nan=False)))

class Observer(Base):
    def __init__(self,args):
        super().__init__('observer',args);self.images={};self.detections={};self.annotated={};self.status={};self.completed_at=None
        self.create_subscription(Image,PREFIX+'/image_raw',self.on_image,10);self.create_subscription(Detection2DArray,PREFIX+'/detections',self.on_detections,10);self.create_subscription(Image,PREFIX+'/annotated',self.on_annotated,10);self.create_subscription(String,PREFIX+'/status',self.on_status,10);self.create_timer(.05,self.tick)
    def on_image(self,msg):
        row={**header(msg.header),'width':msg.width,'height':msg.height,'encoding':msg.encoding,'payload_sha256':digest(bytes(msg.data))};self.images[stamp(msg.header)]=row;self.record(event='image_received',**row)
    def on_detections(self,msg):
        row={**header(msg.header),'detections':bounds(msg)};self.detections[stamp(msg.header)]=row;self.record(event='detections_received',**row)
    def on_annotated(self,msg):
        row={**header(msg.header),'width':msg.width,'height':msg.height,'encoding':msg.encoding,'payload_sha256':digest(bytes(msg.data))};self.annotated[stamp(msg.header)]=row;self.record(event='annotated_received',**row)
    def on_status(self,msg):
        row=json.loads(msg.data);self.status[row['stamp_ns']]=row;self.record(event='status_received',**row)
    def tick(self):
        now=time.monotonic()
        if now-self.started>150:raise RuntimeError('Observer wall timeout')
        expected=len(self.selection['images']);ready=len(self.images)==expected+1 and len(self.status)==expected+1 and len(self.detections)==expected and len(self.annotated)==expected
        if ready:
            if self.completed_at is None:self.completed_at=now
            if now-self.completed_at>1:
                write_json(self.out/'observed.json',{'images':list(self.images.values()),'detections':list(self.detections.values()),'annotated':list(self.annotated.values()),'status':list(self.status.values())});self.done=True

def main():
    p=argparse.ArgumentParser();p.add_argument('role',choices=['publisher','detector','observer']);p.add_argument('--root',required=True);p.add_argument('--out',required=True);p.add_argument('--selection',required=True);p.add_argument('--model',required=True);a=p.parse_args()
    rclpy.init();node=None
    try:
        node={'publisher':Publisher,'detector':Detector,'observer':Observer}[a.role](a)
        while not node.done:rclpy.spin_once(node,timeout_sec=.05)
    finally:
        if node:node.close()
        rclpy.shutdown()

if __name__=='__main__':main()
