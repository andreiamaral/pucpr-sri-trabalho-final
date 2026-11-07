#!/usr/bin/env python3
"""Independent smoke, fixed training, then held-out evaluation of YOLO12n."""
import argparse,datetime as dt,hashlib,json,os,shutil,sys,time,traceback
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
RUNTIME=Path(os.environ.get('SRI_VISION_RUNTIME',str(ROOT/'.runtime')))
os.environ.setdefault('YOLO_CONFIG_DIR',str(RUNTIME/'ultralytics_config'))
os.environ.setdefault('MPLCONFIGDIR',str(RUNTIME/'matplotlib_config'))
os.environ.setdefault('TORCH_HOME',str(RUNTIME/'torch_cache'))
os.environ.setdefault('WANDB_DISABLED','true')
os.environ.setdefault('OMP_NUM_THREADS','8')

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def plain(value):
    if isinstance(value,dict):return {str(k):plain(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [plain(v) for v in value]
    if hasattr(value,'tolist'):return plain(value.tolist())
    if isinstance(value,Path):return str(value)
    return value
def save(path,obj):path.write_text(json.dumps(plain(obj),indent=2,allow_nan=False)+'\n')

def protocol():
    return {'declared_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'exercise':'A06-1 educational custom detection practice','model':'COCO-pretrained YOLO12n, official ultralytics/assets v8.3.0 checkpoint','model_sha256':sha(ROOT/'models/yolo12n.pt'),'dataset_manifest_sha256':sha(ROOT/'resultados/dataset_manifest_selected.json'),'seed':20261018,
      'train':{'epochs':20,'imgsz':416,'batch':8,'device':0,'workers':2,'seed':20261018,'deterministic':True,'amp':False,'optimizer':'SGD','lr0':.01,'lrf':.01,'momentum':.937,'weight_decay':.0005,'warmup_epochs':3.,'patience':0,'freeze':None,'cache':False,'save':True,'save_period':-1,'plots':True,'verbose':False,'close_mosaic':10,'mosaic':1.,'mixup':0.,'copy_paste':0.,'degrees':0.,'translate':.1,'scale':.5,'shear':0.,'perspective':0.,'flipud':0.,'fliplr':.5,'hsv_h':.015,'hsv_s':.7,'hsv_v':.4,'fraction':1.,'cos_lr':False},
      'inference':{'imgsz':416,'batch':8,'device':0,'workers':2,'conf':.001,'iou':.7,'max_det':300,'half':False,'augment':False,'agnostic_nms':False,'rect':False},
      'evaluation':{'fixed_confidence_thresholds':[.25,.50,.75],'matching_iou_threshold':.5,'threshold_selection':'fixed before test; no tuning on test','independent_matching':'class-specific, confidence descending, original index tie break; highest IoU unmatched GT, GT index tie break','native_metrics':'Ultralytics mAP50 and mAP50:95, recorded separately from fixed-threshold counts'},
      'checkpoint_selection':'native best.pt from validation only; all 20 epochs fixed, no test selection','smoke':'one epoch on train+val only, discarded weights; full run restarts original pretrained checkpoint','amp_choice':'float32, no optional AMP-check model download','test_retention':'no model prediction on test until fixed final checkpoint exists'}

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--mode',choices=['declare','smoke','train','evaluate'],required=True);parser.add_argument('--revise-before-training',action='store_true');args=parser.parse_args();protocol_path=ROOT/'resultados/predeclared_protocol.json'
    if args.mode=='declare':
        declaration=protocol()
        if protocol_path.exists():
            if not args.revise_before_training:raise FileExistsError('Protocol already frozen')
            if (ROOT/'attempts').exists() and any((ROOT/'attempts').iterdir()):raise RuntimeError('Cannot revise protocol after experiment starts')
            previous=json.loads(protocol_path.read_text());history=ROOT/'resultados/protocol_history';history.mkdir(exist_ok=True);backup=history/'v1_predeclared_protocol.json'
            if backup.exists():raise FileExistsError(backup)
            shutil.copy2(protocol_path,backup)
            for key in ['train','inference','evaluation','model','model_sha256','seed']:
                if previous[key]!=declaration[key]:raise RuntimeError('This revision may change only dataset selection metadata')
            declaration.update(revision=2,previous_protocol_sha256=sha(backup),revision_reason='Three near-duplicates and four scene-correlated training images excluded before any model execution; model, hyperparameters and thresholds unchanged.')
        save(protocol_path,declaration);print('Protocol frozen');return
    cfg=json.loads(protocol_path.read_text());manifest=json.loads((ROOT/'resultados/dataset_manifest_selected.json').read_text())
    if sha(ROOT/'resultados/dataset_manifest_selected.json')!=cfg['dataset_manifest_sha256']:raise RuntimeError('Dataset selection changed after protocol')
    import torch,ultralytics
    from ultralytics import YOLO,settings
    settings.update({'sync':False,'wandb':False,'comet':False,'clearml':False,'mlflow':False,'neptune':False,'raytune':False,'tensorboard':False})
    if not torch.cuda.is_available():raise RuntimeError('CUDA GPU required')
    torch.manual_seed(cfg['seed']);torch.cuda.manual_seed_all(cfg['seed'])
    attempt=ROOT/'attempts'/(dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+args.mode);attempt.mkdir(parents=True,exist_ok=False);(attempt/'scripts').mkdir()
    for path in (ROOT/'scripts').glob('*.py'):shutil.copy2(path,attempt/'scripts'/path.name)
    shutil.copy2(protocol_path,attempt/'protocol.json');shutil.copy2(ROOT/'datasets/selected.yaml',attempt/'dataset.yaml')
    metadata={'mode':args.mode,'started_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'pid':os.getpid(),'python':sys.version,'torch':torch.__version__,'ultralytics':ultralytics.__version__,'cuda':torch.version.cuda,'gpu':torch.cuda.get_device_name(0),'snapshot_hashes':{p.name:sha(p) for p in (attempt/'scripts').glob('*.py')},'protocol_sha256':sha(protocol_path),'dataset_manifest_sha256':cfg['dataset_manifest_sha256']};save(attempt/'execution.json',metadata);start=time.perf_counter()
    try:
        if args.mode in ['smoke','train']:
            model=YOLO(str(ROOT/'models/yolo12n.pt'));parameters=dict(cfg['train']);parameters.update(data=str(ROOT/'datasets/selected.yaml'),project=str(attempt),name='training',exist_ok=False)
            if args.mode=='smoke':parameters.update(epochs=1,close_mosaic=0)
            save(attempt/'requested_train_args.json',parameters);epoch_times=[];epoch_start=[time.perf_counter()];seen_epochs=set()
            def on_train_start(trainer):
                named=list(trainer.model.named_parameters());save(attempt/'model_training_structure.json',{'names':trainer.model.names,'nc':trainer.model.yaml.get('nc'),'parameters_total':sum(p.numel() for _,p in named),'parameters_trainable':sum(p.numel() for _,p in named if p.requires_grad),'frozen_parameters':[{'name':name,'numel':p.numel()} for name,p in named if not p.requires_grad],'device':str(next(trainer.model.parameters()).device),'initial_checkpoint_sha256':cfg['model_sha256']})
            def on_epoch_end(trainer):
                torch.cuda.synchronize();epoch=trainer.epoch+1;row={'event':'final_validation' if epoch in seen_epochs else 'training_epoch','epoch':epoch,'elapsed_event_s':time.perf_counter()-epoch_start[0],'metrics':plain(trainer.metrics),'fitness':plain(trainer.fitness),'best_fitness':plain(trainer.best_fitness),'device':str(next(trainer.model.parameters()).device),'cuda_allocated_bytes':torch.cuda.memory_allocated(0),'cuda_max_allocated_bytes':torch.cuda.max_memory_allocated(0)};seen_epochs.add(epoch);epoch_times.append(row);save(attempt/'epoch_timings.json',epoch_times);epoch_start[0]=time.perf_counter()
            model.add_callback('on_train_start',on_train_start);model.add_callback('on_fit_epoch_end',on_epoch_end);metrics=model.train(**parameters)
            save(attempt/'validation_results.json',{'results_dict':metrics.results_dict,'ap_class_index':metrics.box.ap_class_index,'all_ap':metrics.box.all_ap,'precision_native':metrics.box.p,'recall_native':metrics.box.r,'f1_native':metrics.box.f1})
            if args.mode=='train':
                for source_name,target_name in [('best.pt','fine_tuned_best.pt'),('last.pt','fine_tuned_last.pt')]:
                    destination=ROOT/'models'/target_name
                    if destination.exists():raise FileExistsError(f'Preserve prior model {destination}')
                    shutil.copy2(attempt/'training/weights'/source_name,destination)
                save(ROOT/'resultados/training_selection.json',{'attempt':attempt.relative_to(ROOT).as_posix(),'best_sha256':sha(ROOT/'models/fine_tuned_best.pt'),'last_sha256':sha(ROOT/'models/fine_tuned_last.pt'),'selection':'validation native best checkpoint, before test evaluation','completed_epochs':len({r['epoch'] for r in epoch_times if r['event']=='training_epoch'})})
        else:
            selection=json.loads((ROOT/'resultados/training_selection.json').read_text());weights=ROOT/'models/fine_tuned_best.pt'
            if sha(weights)!=selection['best_sha256']:raise RuntimeError('Selected checkpoint hash changed')
            model=YOLO(str(weights));native=dict(cfg['inference']);native.update(data=str(ROOT/'datasets/selected.yaml'),split='test',project=str(attempt),name='native_test',plots=True,save_json=False,verbose=False)
            save(attempt/'requested_eval_args.json',native);metrics=model.val(**native)
            save(attempt/'native_test_metrics.json',{'results_dict':metrics.results_dict,'ap_class_index':metrics.box.ap_class_index,'all_ap':metrics.box.all_ap,'precision_native':metrics.box.p,'recall_native':metrics.box.r,'f1_native':metrics.box.f1,'curves':metrics.curves,'curves_results':metrics.curves_results,'speed':metrics.speed,'method':'Ultralytics native validator; p/r/f1 may use optimized curve operating point and differ from fixed thresholds'})
            test=[r for r in manifest['images'] if r['split']=='test'];lookup={str((ROOT/r['image_path']).resolve()):r for r in test};kwargs={k:v for k,v in cfg['inference'].items() if k!='workers'};kwargs.update(save=False,verbose=False,stream=True)
            with (attempt/'predictions_test.jsonl').open('w') as handle:
                for result in model.predict(source=list(lookup),**kwargs):
                    record=lookup[str(Path(result.path).resolve())];boxes=result.boxes;predictions=[{'class_id':int(cls),'confidence':float(conf),'xyxy_pixels':[float(v) for v in xy]} for cls,conf,xy in zip(boxes.cls.cpu().tolist(),boxes.conf.cpu().tolist(),boxes.xyxy.cpu().tolist())]
                    row={'image_path':record['image_path'],'width':result.orig_shape[1],'height':result.orig_shape[0],'predictions':predictions,'speed_ms_per_image':result.speed};handle.write(json.dumps(row,allow_nan=False)+'\n')
            save(ROOT/'resultados/evaluation_selection.json',{'attempt':attempt.relative_to(ROOT).as_posix(),'weights_sha256':sha(weights),'predictions_path':(attempt/'predictions_test.jsonl').relative_to(ROOT).as_posix(),'native_metrics_path':(attempt/'native_test_metrics.json').relative_to(ROOT).as_posix()})
        metadata.update(status='complete',elapsed_s=time.perf_counter()-start,finished_utc=dt.datetime.now(dt.timezone.utc).isoformat(),cuda_max_allocated_bytes=torch.cuda.max_memory_allocated(0))
    except Exception as exc:
        metadata.update(status='failed',error=repr(exc),traceback=traceback.format_exc(),elapsed_s=time.perf_counter()-start);raise
    finally:save(attempt/'execution.json',metadata)
    print(json.dumps({'attempt':str(attempt),'status':metadata['status'],'elapsed_s':metadata['elapsed_s']},indent=2))

if __name__=='__main__':main()
