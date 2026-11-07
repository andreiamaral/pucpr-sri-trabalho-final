"""Launch three isolated ROS processes and verify actual topic delivery."""
from pathlib import Path
import argparse,datetime,hashlib,json,math,os,signal,subprocess,time,shutil
ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):return json.loads(p.read_text(encoding='utf-8'))
def rows(p):return [json.loads(x) for x in p.read_text(encoding='utf-8').splitlines() if x.strip()]
def save(p,v):p.write_text(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
def verify(out,selection):
    pub=load(out/'published.json');obs=load(out/'observed.json');det=rows(out/'detector.jsonl');ready=next(x for x in det if x['event']=='ready');expected=len(selection['images']);checks=[]
    def check(name,value):checks.append({'name':name,'passed':bool(value)})
    check('published_expected_frames',len(pub)==expected+1)
    check('received_expected_frames',len(obs['images'])==expected+1)
    check('detections_and_annotation_for_each_valid_frame',len(obs['detections'])==len(obs['annotated'])==expected)
    check('all_status_received',len(obs['status'])==expected+1)
    check('detector_executed_on_cuda',ready['device'].startswith('cuda'))
    ims={r['stamp_ns']:r for r in obs['images']};ds={r['stamp_ns']:r for r in obs['detections']};anns={r['stamp_ns']:r for r in obs['annotated']};ss={r['stamp_ns']:r for r in obs['status']}
    dr={r['stamp_ns']:r for r in det if r['event']=='result'}
    check('unique_published_stamps',len({r['stamp_ns'] for r in pub})==len(pub))
    check('received_pixels_identical',all(r['stamp_ns'] in ims and ims[r['stamp_ns']]['payload_sha256']==r['pixel_sha256'] for r in pub))
    valid=[r for r in pub if not r['invalid_test']];invalid=[r for r in pub if r['invalid_test']]
    check('valid_inputs_inferred_and_delivered',all(ss[r['stamp_ns']]['status']=='ok' and dr[r['stamp_ns']]['input_pixel_sha256']==r['pixel_sha256'] and dr[r['stamp_ns']]['detections']==ds[r['stamp_ns']]['detections'] for r in valid))
    check('headers_and_sizes_preserved',all(anns[r['stamp_ns']]['width']==r['width'] and anns[r['stamp_ns']]['height']==r['height'] and ds[r['stamp_ns']]['frame_id']==r['frame_id']==anns[r['stamp_ns']]['frame_id'] for r in valid))
    boxes_ok=True;count=0
    for r in valid:
        boxes=ds[r['stamp_ns']]['detections'];count+=len(boxes)
        for b in boxes:
            x1,y1,x2,y2=b['xyxy'];score=b['score'];cid=int(b['class_id'])
            boxes_ok &= all(math.isfinite(x) for x in [x1,y1,x2,y2,score]) and 0<=cid<len(ready['classes']) and .25<=score<=1 and -.001<=x1<=x2<=r['width']+.001 and -.001<=y1<=y2<=r['height']+.001
    check('boxes_classes_scores_valid',boxes_ok)
    check('invalid_encoding_rejected_without_detections',len(invalid)==1 and all(ss[r['stamp_ns']]['status']=='error' and r['stamp_ns'] not in ds and r['stamp_ns'] not in anns and 'Unsupported image encoding' in ss[r['stamp_ns']]['error'] for r in invalid))
    observer_log=rows(out/'observer.jsonl')
    check('no_duplicate_delivery_records',sum(x['event']=='image_received' for x in observer_log)==expected+1 and sum(x['event']=='detections_received' for x in observer_log)==expected)
    latency=[dr[r['stamp_ns']]['predict_synchronized_wall_s'] for r in valid]
    result={'all_passed':all(c['passed'] for c in checks),'check_count':len(checks),'checks':checks,'valid_images':len(valid),'invalid_messages':len(invalid),'detection_count':count,'model_sha256':ready['model_sha256'],'gpu':ready['gpu'],'device':ready['device'],'classes':ready['classes'],'inference_parameters':ready['parameters'],
        'predict_synchronized_wall_s':{'min':min(latency),'max':max(latency),'mean':sum(latency)/len(latency)},'source_sha256':{p.name:sha(p) for p in [out/'published.json',out/'observed.json',out/'detector.jsonl',out/'publisher.jsonl',out/'observer.jsonl']},
        'scope':'Twelve deterministic held-out dataset images replayed through actual ROS 2 topics; fresh GPU inference in detector process. One additional invalid-encoding message. No physical camera, tracking, 3D pose, safety deployment or robot motion.'}
    save(out/'verification.json',result);return result
def main():
    p=argparse.ArgumentParser();p.add_argument('--python',required=True);p.add_argument('--model',required=True);p.add_argument('--selection',required=True);a=p.parse_args();selection=load(Path(a.selection));out=ROOT/'ros'/'attempts'/datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ');out.mkdir(parents=True)
    for source in [Path(__file__),ROOT/'ros/replay_nodes.py',Path(a.selection)]:shutil.copy2(source,out/source.name)
    env=os.environ.copy();env.update(ROS_DOMAIN_ID='202',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR=str(out/'ros_logs'))
    procs=[];handles=[];record={'started_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'ros_domain_id':202,'commands':[],'source_sha256':{'run_replay.py':sha(Path(__file__)),'replay_nodes.py':sha(ROOT/'ros/replay_nodes.py'),'selection.json':sha(Path(a.selection)),'model':sha(Path(a.model))}}
    try:
        for role in ['observer','detector','publisher']:
            cmd=[a.python,str(ROOT/'ros/replay_nodes.py'),role,'--root',str(ROOT),'--out',str(out),'--selection',a.selection,'--model',a.model]
            handle=(out/(role+'.log')).open('w');handles.append(handle);proc=subprocess.Popen(cmd,env=env,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True);procs.append((role,proc));record['commands'].append({'role':role,'argv':cmd,'pid':proc.pid})
        limit=time.monotonic()+175
        while any(proc.poll() is None for _,proc in procs) and time.monotonic()<limit:
            if any(proc.poll() not in (None,0) for _,proc in procs):raise RuntimeError('ROS node failed; see preserved logs')
            time.sleep(.2)
        if any(proc.poll() is None for _,proc in procs):raise TimeoutError('Replay exceeded wall limit')
        record['verification']=verify(out,selection)
        if not record['verification']['all_passed']:raise RuntimeError('Replay verification failed')
    finally:
        cleanup=[]
        for role,proc in procs:
            if proc.poll() is None:
                try:os.killpg(proc.pid,signal.SIGTERM)
                except ProcessLookupError:pass
                try:proc.wait(timeout=3)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=3)
            try:os.killpg(proc.pid,0);absent=False
            except ProcessLookupError:absent=True
            cleanup.append({'role':role,'pgid':proc.pid,'exit_code':proc.poll(),'process_group_absent':absent})
        for h in handles:h.close()
        record['cleanup']=cleanup;record['finished_utc']=datetime.datetime.now(datetime.timezone.utc).isoformat();save(out/'execution.json',record)
    save(ROOT/'ros/selected_run.json',{'path':out.relative_to(ROOT).as_posix(),'all_passed':True,'all_process_groups_absent':all(x['process_group_absent'] for x in record['cleanup'])})
    print(json.dumps({'folder':str(out),'verification':record['verification'],'cleanup':record['cleanup']},ensure_ascii=False,indent=2))
if __name__=='__main__':main()
