#!/usr/bin/env python3
"""Independent data/box-matching audit. Never trains or imports executor modules."""
from pathlib import Path
from collections import Counter, defaultdict
import argparse,datetime,hashlib,json,math,struct

ROOT=Path(__file__).resolve().parent
CONFIDENCES=(.25,.50,.75)

def load(path):
    return json.loads(path.read_text(encoding='utf-8-sig'),parse_constant=lambda x: (_ for _ in ()).throw(ValueError('Non-standard JSON '+x)))

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def iou(a,b):
    overlap=max(0.,min(a[2],b[2])-max(a[0],b[0]))*max(0.,min(a[3],b[3])-max(a[1],b[1]))
    area_a=max(0.,a[2]-a[0])*max(0.,a[3]-a[1]);area_b=max(0.,b[2]-b[0])*max(0.,b[3]-b[1])
    union=area_a+area_b-overlap
    return overlap/union if union>0 else 0.

def ratios(tp,fp,fn):
    return {'TP':tp,'FP':fp,'FN':fn,'precision':tp/(tp+fp) if tp+fp else None,'recall':tp/(tp+fn) if tp+fn else None,'F1':2*tp/(2*tp+fp+fn) if 2*tp+fp+fn else None}

def associate(ground_truth,predictions,confidence,overlap=.5):
    """Each list uses class_id, xyxy; predictions also score. Stable index ties."""
    eligible=sorted((i for i,p in enumerate(predictions) if p['score']>=confidence),key=lambda i:(-predictions[i]['score'],i))
    unused=set(range(len(ground_truth)));matches=[];false_positives=[]
    for index in eligible:
        prediction=predictions[index]
        candidates=[(iou(prediction['xyxy'],ground_truth[j]['xyxy']),j) for j in unused if ground_truth[j]['class_id']==prediction['class_id']]
        candidates.sort(key=lambda x:(-x[0],x[1]))
        if candidates and candidates[0][0]>=overlap:
            value,j=candidates[0];unused.remove(j);matches.append({'prediction_index':index,'label_index':j,'class_id':prediction['class_id'],'IoU':value})
        else:false_positives.append(index)
    return matches,false_positives,sorted(unused)

def evaluate(records,class_names,confidence):
    """records: image_id, ground_truth list, predictions list; no model execution."""
    counts={i:Counter(TP=0,FP=0,FN=0) for i in range(len(class_names))};details=[]
    for row in records:
        matches,false_positives,false_negatives=associate(row['ground_truth'],row['predictions'],confidence)
        for m in matches:counts[m['class_id']]['TP']+=1
        for i in false_positives:counts[row['predictions'][i]['class_id']]['FP']+=1
        for i in false_negatives:counts[row['ground_truth'][i]['class_id']]['FN']+=1
        details.append({'image_id':row['image_id'],'matches':matches,'false_positive_indices':false_positives,'false_negative_indices':false_negatives})
    per_class=[{'class_id':i,'class_name':name,'support':counts[i]['TP']+counts[i]['FN'],**ratios(counts[i]['TP'],counts[i]['FP'],counts[i]['FN'])} for i,name in enumerate(class_names)]
    totals=Counter()
    for count in counts.values():totals.update(count)
    return {'confidence':confidence,'matching_IoU':.5,'classes':per_class,'micro':ratios(totals['TP'],totals['FP'],totals['FN']),'images':details}

def inventory_recalculation(path):
    from PIL import Image
    inventory=load(path);byte_errors=[];pixel_errors=[];label_errors=[];actual_counts={};groups={k:defaultdict(list) for k in ['bytes','RGB']}
    for row in inventory['images']:
        image_path=ROOT/row['image_path'];label_path=ROOT/row['label_path'];image_hash=sha(image_path);label_hash=sha(label_path)
        if image_hash!=row['image_sha256'] or label_hash!=row['label_sha256']:byte_errors.append(row['image_path'])
        with Image.open(image_path) as image:
            rgb=image.convert('RGB');width,height=rgb.size;pixel_hash=hashlib.sha256(f'RGB:{width}x{height}:'.encode()+rgb.tobytes()).hexdigest()
        if pixel_hash!=row['rgb_sha256'] or [width,height]!=[row['width'],row['height']]:pixel_errors.append(row['image_path'])
        labels=[]
        for line in label_path.read_text(encoding='utf-8-sig').splitlines():
            if not line.strip():continue
            values=[float(x) for x in line.split()]
            if len(values)!=5 or not all(math.isfinite(x) for x in values):raise ValueError('Invalid label '+row['label_path'])
            category,cx,cy,w,h=values
            if category!=int(category) or not 0<=category<len(inventory['classes']) or not 0<=cx<=1 or not 0<=cy<=1 or not 0<w<=1 or not 0<h<=1:
                raise ValueError('Invalid class/normalized box '+row['label_path'])
            if cx-w/2 < -1e-6 or cy-h/2 < -1e-6 or cx+w/2 > 1+1e-6 or cy+h/2 > 1+1e-6:
                raise ValueError('Box outside image '+row['label_path'])
            labels.append({'class_id':int(category),'xywh_normalized':[cx,cy,w,h],'xyxy_pixels':[(cx-w/2)*width,(cy-h/2)*height,(cx+w/2)*width,(cy+h/2)*height]})
        if len(labels)!=len(row['labels']) or any(any(a[k]!=b[k] for k in ['class_id','xywh_normalized','xyxy_pixels']) for a,b in zip(labels,row['labels'])):label_errors.append(row['label_path'])
        count=actual_counts.setdefault(row['split'],{'images':0,'boxes':0,'class_counts':Counter()});count['images']+=1;count['boxes']+=len(labels);count['class_counts'].update(str(x['class_id']) for x in labels)
        groups['bytes'][image_hash].append(row);groups['RGB'][pixel_hash].append(row)
    overlaps={key:[{'hash':digest,'members':[r['image_path'] for r in rows],'splits':sorted(set(r['split'] for r in rows))} for digest,rows in mapping.items() if len(rows)>1] for key,mapping in groups.items()}
    return {'all_bytes_match':not byte_errors,'all_RGB_and_dimensions_match':not pixel_errors,'all_labels_match':not label_errors,'counts_match':actual_counts==inventory['splits'],'byte_errors':byte_errors,'pixel_errors':pixel_errors,'label_errors':label_errors,'counts':actual_counts,'duplicate_groups':overlaps,'source_sha256':sha(path)}

def rows(path):
    return [json.loads(line,parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x))) for line in path.read_text(encoding='utf-8-sig').splitlines() if line.strip()]

def same(a,b,tolerance=1e-12):
    if a is None or b is None:return a is b
    return abs(a-b)<=tolerance

def save(path,obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def label_duplicate_audit(manifest):
    summary={};details=[]
    for split in ['train','val','test']:
        count={'images':0,'original_boxes':0,'duplicates_exact_numeric':0,'duplicates_after_float32':0,'effective_unique_float32_boxes':0};summary[split]=count
        for row in manifest['images']:
            if row['split']!=split:continue
            nums=[tuple(float(x) for x in line.split()) for line in (ROOT/row['label_path']).read_text().splitlines() if line.strip()]
            f32=[tuple(struct.unpack('<f',struct.pack('<f',x))[0] for x in values) for values in nums]
            count['images']+=1;count['original_boxes']+=len(nums);count['duplicates_exact_numeric']+=len(nums)-len(set(nums));count['duplicates_after_float32']+=len(f32)-len(set(f32));count['effective_unique_float32_boxes']+=len(set(f32))
            if len(f32)!=len(set(f32)):
                groups=defaultdict(list)
                for index,values in enumerate(f32):groups[values].append(index+1)
                details.append({'image_path':row['image_path'],'label_path':row['label_path'],'split':split,'original_boxes':len(nums),'effective_boxes':len(set(f32)),'duplicate_groups':[{'line_numbers_1based':v,'values_float32':list(k)} for k,v in groups.items() if len(v)>1]})
    return {'splits':summary,'duplicates':details}

def replay_audit(check,use,metrics,sources,manifest,train_execution,best_hash):
    from PIL import Image
    selection=use('ros/selection.json');chosen=use('ros/selected_run.json');folder=ROOT/chosen['path']
    execution=use(folder.relative_to(ROOT)/'execution.json');published=use(folder.relative_to(ROOT)/'published.json');observed=use(folder.relative_to(ROOT)/'observed.json')
    detector_path=folder/'detector.jsonl';observer_path=folder/'observer.jsonl';sources.update([detector_path,observer_path]);detector=rows(detector_path);observer=rows(observer_path)
    ready=[r for r in detector if r['event']=='ready'];results={r['stamp_ns']:r for r in detector if r['event']=='result'}
    expected=sorted((r for r in manifest['images'] if r['split']=='test'),key=lambda r:(r['image_sha256'],r['image_path']))[:12]
    check('ROS_sample_is_first_twelve_hashes_selected_before_training',len(selection['images'])==12 and [r['path'] for r in selection['images']]==[r['image_path'] for r in expected] and selection['selected_utc']<train_execution['started_utc'] and selection['manifest_sha256']==sha(ROOT/'resultados/dataset_manifest_selected.json'))
    check('ROS_three_actual_processes_recorded_and_cleaned',len(execution['commands'])==3 and {r['role'] for r in execution['commands']}=={'publisher','detector','observer'} and len({r['pid'] for r in execution['commands']})==3 and all(r['exit_code']==0 and r['process_group_absent'] for r in execution['cleanup']))
    check('ROS_selected_checkpoint_executed_on_CUDA',len(ready)==1 and ready[0]['model_sha256']==best_hash and ready[0]['device'].startswith('cuda') and '5080' in ready[0]['gpu'])
    valid=[r for r in published if not r['invalid_test']];invalid=[r for r in published if r['invalid_test']]
    check('ROS_twelve_valid_and_one_invalid_unique_image_messages',len(valid)==12 and len(invalid)==1 and len(published)==len({r['stamp_ns'] for r in published})==13 and [r['source'] for r in valid]==[r['image_path'] for r in expected])
    ims={r['stamp_ns']:r for r in observed['images']};ds={r['stamp_ns']:r for r in observed['detections']};anns={r['stamp_ns']:r for r in observed['annotated']};statuses={r['stamp_ns']:r for r in observed['status']}
    pixel_ok=True;transport_ok=True;boxes_ok=True;det_count=0
    for pub in valid:
        stamp=pub['stamp_ns'];path=ROOT/pub['source'];item=next(r for r in expected if r['image_path']==pub['source'])
        with Image.open(path) as image:
            rgb=image.convert('RGB');r,g,b=rgb.split();bgr=Image.merge('RGB',(b,g,r)).tobytes();pixel_hash=hashlib.sha256(bgr).hexdigest()
        pixel_ok &= sha(path)==pub['source_sha256']==item['image_sha256'] and pixel_hash==pub['pixel_sha256']==ims[stamp]['payload_sha256']==results[stamp]['input_pixel_sha256']
        transport_ok &= results[stamp]['detections']==ds[stamp]['detections'] and results[stamp]['status']==statuses[stamp]['status']=='ok' and all(row['frame_id']==pub['frame_id'] for row in [ims[stamp],ds[stamp],anns[stamp],results[stamp]]) and anns[stamp]['width']==pub['width']==item['width'] and anns[stamp]['height']==pub['height']==item['height']
        for box in ds[stamp]['detections']:
            x1,y1,x2,y2=box['xyxy'];score=box['score'];category=int(box['class_id']);det_count+=1
            boxes_ok &= all(math.isfinite(x) for x in [x1,y1,x2,y2,score]) and 0<=category<11 and .25<=score<=1 and -.001<=x1<x2<=pub['width']+.001 and -.001<=y1<y2<=pub['height']+.001
    check('ROS_pixels_independently_decoded_and_delivery_hashes_match',pixel_ok)
    check('ROS_boxes_headers_dimensions_transport_preserved',transport_ok and boxes_ok and len(ds)==len(anns)==12 and len(ims)==len(statuses)==13)
    check('ROS_invalid_encoding_rejected_without_prediction',all(r['stamp_ns'] in statuses and statuses[r['stamp_ns']]['status']=='error' and 'Unsupported image encoding' in statuses[r['stamp_ns']]['error'] and r['stamp_ns'] not in ds and r['stamp_ns'] not in anns for r in invalid))
    event_counts=Counter(r['event'] for r in observer)
    check('ROS_raw_observer_events_not_just_overwritten_dictionary',event_counts['image_received']==13 and event_counts['status_received']==13 and event_counts['detections_received']==12 and event_counts['annotated_received']==12)
    for path in folder.rglob('*'):
        if path.is_file():sources.add(path)
    durations=[results[r['stamp_ns']]['predict_synchronized_wall_s'] for r in valid]
    metrics['ROS_replay']={'valid_images':12,'invalid_messages':1,'detections_delivered':det_count,'predict_synchronized_wall_s':{'min':min(durations),'mean':sum(durations)/len(durations),'max':max(durations)},'scope':'Twelve retained test images replayed through ROS2 with fresh inference and one rejected encoding; not a new test set, camera run, calibrated 3D pose or model benchmark.'}

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--dataset-only',action='store_true');args=parser.parse_args()
    inventory_path=ROOT/'resultados/dataset_inventory_original.json';data=inventory_recalculation(inventory_path)
    if args.dataset_only:
        save(ROOT/'resultados/audit_dataset_pretraining.json',data);print(json.dumps(data,indent=2));return
    checks=[];sources=set();metrics={}
    def use(rel):
        path=ROOT/rel;sources.add(path);return load(path)
    def check(name,value,detail=None):
        entry={'name':name,'passed':bool(value)}
        if detail is not None:entry['detail']=detail
        checks.append(entry)
    original=use('resultados/dataset_inventory_original.json');manifest=use('resultados/dataset_manifest_selected.json');cfg=use('resultados/predeclared_protocol.json')
    check('dataset_bytes_labels_pixels_dimensions_recalculated',all(data[k] for k in ['all_bytes_match','all_RGB_and_dimensions_match','all_labels_match','counts_match']))
    check('official_split_counts_and_all_classes', {k:v['images'] for k,v in data['counts'].items()}=={'train':1132,'val':143,'test':141} and all(set(v['class_counts'])==set(map(str,range(11))) for v in data['counts'].values()))
    families=Counter(r['source_family'] for r in original['images'])
    check('no_exact_byte_RGB_or_filename_family_duplicates',not data['duplicate_groups']['bytes'] and not data['duplicate_groups']['RGB'] and max(families.values())==1)
    review=use('resultados/audit_perceptual_review.json');screen=use('resultados/audit_perceptual_candidates_d16.json');excluded=set(review['excluded_training_image_paths']);expected_selected=[r for r in original['images'] if r['image_path'] not in excluded]
    check('exactly_seven_reviewed_training_exclusions_originals_unchanged',len(excluded)==7 and all('/train/' in p for p in excluded) and manifest['images']==expected_selected and manifest['classes']==original['classes'] and manifest['source_inventory_sha256']==sha(inventory_path))
    check('perceptual_screen_visual_review_recorded_before_training',screen['candidate_count']==review['reviewed_candidates']==7 and screen['maximum_hamming_distance']==review['maximum_hamming_distance']==16 and review['screening_report_sha256']==sha(ROOT/'resultados/audit_perceptual_candidates_d16.json') and review['reviewed_before_training'])
    dataset_yaml=use('datasets/selected.yaml');lists_ok=dataset_yaml['names']==manifest['classes']
    for split in ['train','val','test']:
        path=ROOT/'datasets'/dataset_yaml[split];sources.add(path)
        listed=[(path.parent/x.strip()).resolve() for x in path.read_text(encoding='utf-8-sig').splitlines() if x.strip()]
        expected_paths=[(ROOT/r['image_path']).resolve() for r in manifest['images'] if r['split']==split]
        lists_ok &= len(listed)==len(set(listed))==len(expected_paths) and set(listed)==set(expected_paths)
    check('actual_training_validation_test_file_lists_match_effective_manifest',lists_ok)
    duplicate_labels=label_duplicate_audit(manifest);saved_duplicates=use('resultados/audit_label_duplicates.json')
    check('one_training_label_duplicate_only_no_validation_test_float32_collapse',all(duplicate_labels[k]==saved_duplicates[k] for k in ['splits','duplicates']) and {k:v['duplicates_after_float32'] for k,v in duplicate_labels['splits'].items()}=={'train':1,'val':0,'test':0})
    check('dataset_manifest_frozen_in_protocol',cfg['dataset_manifest_sha256']==sha(ROOT/'resultados/dataset_manifest_selected.json'))
    metrics['dataset_original']=data['counts'];metrics['dataset_duplicates']=data['duplicate_groups'];metrics['dataset_effective']={split:{'images':sum(r['split']==split for r in manifest['images']),'boxes':sum(len(r['labels']) for r in manifest['images'] if r['split']==split),'class_counts':dict(Counter(str(g['class_id']) for r in manifest['images'] if r['split']==split for g in r['labels']))} for split in ['train','val','test']};metrics['perceptual_exclusions']={'images':sorted(excluded),'classification_counts':review['classification_counts'],'not_a_guarantee_of_scene_independence':True};metrics['loader_label_deduplication']=duplicate_labels
    train_selection=use('resultados/training_selection.json');eval_selection=use('resultados/evaluation_selection.json')
    train_dir=ROOT/train_selection['attempt'];eval_dir=ROOT/eval_selection['attempt']
    te=use(train_dir.relative_to(ROOT)/'execution.json');ee=use(eval_dir.relative_to(ROOT)/'execution.json')
    environment=use('resultados/environment_ready.json')
    check('pinned_runtime_matches_training_evaluation_and_CUDA_probe',all(e['ultralytics']=='8.3.221' and e['torch']=='2.9.1+cu128' and e['cuda']=='12.8' for e in [te,ee]) and environment['torch']['cuda_available'] and environment['torch']['cuda_smoke']['finite'] and environment['torch']['cuda_smoke']['device'].startswith('cuda'))
    dependencies=use('resultados/runtime_dependency_validation.json');dependency_checks=dependencies['dependency_checks'];warnings=dependencies['venv_pip_check']['stdout_lines']
    check('dependency_report_scoped_and_inherited_pip_warnings_preserved',len(dependency_checks)==55 and len(set(dependencies['visited_packages']))==38 and all(r['passed'] for r in dependency_checks) and not dependencies['errors'] and dependencies['core_dependencies_pass'] and dependencies['system_pip_check']['returncode']==dependencies['venv_pip_check']['returncode']==1 and warnings==dependencies['system_pip_check']['stdout_lines'] and len(warnings)==11 and not dependencies['new_pip_check_messages'])
    metrics['runtime_dependencies']={'recorded_dependency_relations':len(dependency_checks),'recorded_visited_packages':len(dependencies['visited_packages']),'recorded_relations_passed':sum(r['passed'] for r in dependency_checks),'global_pip_check_passed':False,'unchanged_inherited_pip_check_warnings':warnings,'scope':'The audit verifies the saved report consistency and actual detector execution, not a clean dependency state for every inherited system package.'}
    times=use(train_dir.relative_to(ROOT)/'epoch_timings.json');structure=use(train_dir.relative_to(ROOT)/'model_training_structure.json');requested=use(train_dir.relative_to(ROOT)/'requested_train_args.json')
    trained=[r for r in times if r['event']=='training_epoch'];final_val=[r for r in times if r['event']=='final_validation']
    check('twenty_unique_epochs_plus_separate_final_validation',len(trained)==20 and sorted(r['epoch'] for r in trained)==list(range(1,21)) and train_selection['completed_epochs']==20 and len(final_val)==1)
    check('predeclared_train_parameters_executed',all(requested.get(k)==v for k,v in cfg['train'].items()))
    check('real_CUDA_training_parameters_and_epoch_allocations',structure['device'].startswith('cuda') and 0<structure['parameters_trainable']<=structure['parameters_total'] and structure['nc']==11 and all(r['device'].startswith('cuda') and r['cuda_allocated_bytes']>0 and r['cuda_max_allocated_bytes']>0 for r in trained) and '5080' in te['gpu'])
    check('frozen_protocol_dataset_and_scripts_match_attempt_snapshots',all(e['protocol_sha256']==sha(ROOT/'resultados/predeclared_protocol.json') and e['dataset_manifest_sha256']==cfg['dataset_manifest_sha256'] for e in [te,ee]) and all(sha(d/'scripts'/name)==digest for d,e in [(train_dir,te),(eval_dir,ee)] for name,digest in e['snapshot_hashes'].items()))
    model_paths=[ROOT/'models/yolo12n.pt',ROOT/'models/fine_tuned_best.pt',ROOT/'models/fine_tuned_last.pt'];sources.update(model_paths)
    check('checkpoint_identities_and_restarting_pretrained_source',sha(model_paths[0])==cfg['model_sha256']==structure['initial_checkpoint_sha256'] and sha(model_paths[1])==train_selection['best_sha256']==eval_selection['weights_sha256']==sha(train_dir/'training/weights/best.pt') and sha(model_paths[2])==train_selection['last_sha256']==sha(train_dir/'training/weights/last.pt'))
    fitness=[r['fitness'] for r in trained];best=max(fitness);best_epochs=[r['epoch'] for r in trained if same(r['fitness'],best)]
    check('validation_fitness_is_mAP50_95_and_running_best',all(same(r['fitness'],r['metrics']['metrics/mAP50-95(B)']) and same(r['best_fitness'],max(fitness[:i+1])) for i,r in enumerate(trained)))
    check('successful_train_finished_before_test_evaluation',te['status']==ee['status']=='complete' and te['finished_utc']<=ee['started_utc'] and cfg['declared_utc']<te['started_utc'])
    native=use(eval_selection['native_metrics_path']);pred_path=ROOT/eval_selection['predictions_path'];sources.add(pred_path);pred=rows(pred_path)
    test={r['image_path']:r for r in manifest['images'] if r['split']=='test'}
    check('predictions_cover_exactly_all_141_test_images_once',len(pred)==141 and len({r['image_path'] for r in pred})==141 and set(test)=={r['image_path'] for r in pred})
    records=[];prediction_valid=True;prediction_count=0;degenerate=[]
    for row in pred:
        gt=test[row['image_path']];prediction_valid &= row['width']==gt['width'] and row['height']==gt['height'] and len(row['predictions'])<=cfg['inference']['max_det']
        for p in row['predictions']:
            b=p['xyxy_pixels'];c=p['class_id'];s=p['confidence'];prediction_count+=1
            prediction_valid &= isinstance(c,int) and 0<=c<11 and math.isfinite(s) and .001<=s<=1 and len(b)==4 and all(math.isfinite(x) for x in b) and -.001<=b[0]<=b[2]<=row['width']+.001 and -.001<=b[1]<=b[3]<=row['height']+.001
            if b[0]==b[2] or b[1]==b[3]:degenerate.append({'image_path':row['image_path'],'confidence':s,'class_id':c,'xyxy_pixels':b})
        records.append({'image_id':row['image_path'],'ground_truth':[{'class_id':g['class_id'],'xyxy':g['xyxy_pixels']} for g in gt['labels']],'predictions':[{'class_id':p['class_id'],'xyxy':p['xyxy_pixels'],'score':p['confidence']} for p in row['predictions']]})
    check('prediction_classes_scores_coordinates_original_dimensions_valid',prediction_valid)
    metrics['degenerate_predictions']={'count':len(degenerate),'maximum_confidence':max((r['confidence'] for r in degenerate),default=None),'counts_at_fixed_thresholds':{str(c):sum(r['confidence']>=c for r in degenerate) for c in CONFIDENCES},'handling':'Preserved in original postNMS export. Non-inverted zero-area predictions have IoU 0 and count as FP if above an evaluation threshold; none excluded from raw.'}
    eval_args=use(eval_dir.relative_to(ROOT)/'requested_eval_args.json')
    check('native_test_config_and_postNMS_export_settings_declared',eval_args['split']=='test' and all(eval_args[k]==v for k,v in cfg['inference'].items()) and cfg['evaluation']['fixed_confidence_thresholds']==list(CONFIDENCES) and cfg['evaluation']['matching_iou_threshold']==.5)
    fixed=use('resultados/contagens/metrics.json');association_path=ROOT/'resultados/contagens/associations.jsonl';sources.add(association_path)
    associations=rows(association_path);by_key={(r['confidence_threshold'],r['image_path'],r['class_id']):r for r in associations}
    check('association_export_unique_complete_image_class_threshold_coverage',len(associations)==len(by_key)==141*11*3)
    independent=[]
    for confidence in CONFIDENCES:
        result=evaluate(records,manifest['classes'],confidence);exported=next(r for r in fixed['thresholds'] if r['confidence_threshold']==confidence)
        def counts_equal(a,b):
            return all(a[x]==b[y] for x,y in [('TP','tp'),('FP','fp'),('FN','fn')]) and all(same(a[x],b[y]) for x,y in [('precision','precision'),('recall','recall'),('F1','f1')])
        check(f'micro_counts_and_ratios_independent_conf_{confidence}',counts_equal(result['micro'],exported['micro']))
        exp_classes={r['class_id']:r for r in exported['per_class']}
        check(f'every_class_counts_support_ratios_conf_{confidence}',all(counts_equal(r,exp_classes[r['class_id']]) and r['support']==exp_classes[r['class_id']]['gt_count'] for r in result['classes']))
        pair_errors=[]
        record_by_id={r['image_id']:r for r in records}
        for detail in result['images']:
            record=record_by_id[detail['image_id']]
            for category in range(11):
                other=by_key[(confidence,detail['image_id'],category)]
                own_matches={(m['prediction_index'],m['label_index']):m['IoU'] for m in detail['matches'] if m['class_id']==category}
                other_matches={(m['prediction_index'],m['gt_index']):m['iou'] for m in other['matches']}
                own_fp=sorted(i for i in detail['false_positive_indices'] if record['predictions'][i]['class_id']==category)
                own_fn=sorted(i for i in detail['false_negative_indices'] if record['ground_truth'][i]['class_id']==category)
                if set(own_matches)!=set(other_matches) or any(not same(v,other_matches[k]) for k,v in own_matches.items() if k in other_matches) or own_fp!=sorted(m['prediction_index'] for m in other['false_positives']) or own_fn!=sorted(m['gt_index'] for m in other['false_negatives']):pair_errors.append([detail['image_id'],category])
        check(f'all_pairs_IoU_FP_FN_indices_independent_conf_{confidence}',not pair_errors,pair_errors[:5])
        independent.append({k:v for k,v in result.items() if k!='images'})
    indices=native['ap_class_index'];matrix=native['all_ap'];nd=native['results_dict'];native_valid=len(indices)==len(matrix)==11 and set(indices)==set(range(11)) and all(len(v)==10 and all(math.isfinite(x) and 0<=x<=1 for x in v) for v in matrix)
    check('native_AP_matrix_class_IoU_dimensions_finite',native_valid)
    check('native_mAP_means_consistent_without_independent_AP_claim',same(sum(r[0] for r in matrix)/len(matrix),nd['metrics/mAP50(B)']) and same(sum(sum(r)/10 for r in matrix)/len(matrix),nd['metrics/mAP50-95(B)']))
    check('native_P_R_F1_vectors_are_distinct_curve_operating_point',len(native['precision_native'])==len(native['recall_native'])==len(native['f1_native'])==11 and same(sum(native['precision_native'])/11,nd['metrics/precision(B)']) and same(sum(native['recall_native'])/11,nd['metrics/recall(B)']) and all(same(f,2*p*r/(p+r+1e-16),1e-10) for p,r,f in zip(native['precision_native'],native['recall_native'],native['f1_native'])))
    metrics.update({'training':{'epoch_count':len(trained),'validation_best_fitness':best,'best_epochs':best_epochs,'selected_native_checkpoint_tie_policy':'Ultralytics updates best.pt on equality; final matching best epoch is the last equal maximum','elapsed_training_s':te['elapsed_s'],'gpu':te['gpu'],'device':structure['device'],'parameters_total':structure['parameters_total'],'parameters_trainable':structure['parameters_trainable'],'frozen_parameters':structure['frozen_parameters']},'test_images':len(test),'ground_truth_boxes':sum(len(r['labels']) for r in test.values()),'predictions_low_confidence':prediction_count,'fixed_thresholds':independent,'native_AP':{'mAP50':nd['metrics/mAP50(B)'],'mAP50_95':nd['metrics/mAP50-95(B)'],'per_class':[{'class_id':i,'class_name':manifest['classes'][i],'AP50':v[0],'AP50_95':sum(v)/10} for i,v in zip(indices,matrix)],'not_independently_recalculated':True}})
    replay_audit(check,use,metrics,sources,manifest,te,train_selection['best_sha256'])
    plot_path=ROOT/'visuais/proveniencia_figuras.json'
    if plot_path.exists():
        plot=use(plot_path.relative_to(ROOT));check('plot_recorded_inputs_and_outputs_have_current_hashes',all(sha(ROOT/p)==v for p,v in plot['inputs'].items()) and all(sha(plot_path.parent/p)==v for p,v in plot['outputs'].items()))
        sources.update(ROOT/p for p in plot['inputs']);sources.update(plot_path.parent/p for p in plot['outputs'])
    for folder in [train_dir,eval_dir]:
        for path in folder.rglob('*'):
            if path.is_file() and path.suffix in ['.py','.json','.csv','.yaml','.yml','.jsonl']:sources.add(path)
    for rel in ['METODO_E_CRITERIOS.md','README_EXECUCAO.md','resultados/download_manifest.json','resultados/environment_ready.json','resultados/runtime_requirements_lock.txt','resultados/runtime_dependency_validation.json','resultados/provenance_checks.json','resultados/dataset_exclusions.json']:
        path=ROOT/rel
        if path.exists():sources.add(path)
    sources.update(p for p in (ROOT/'fontes').glob('*') if p.is_file())
    sources.update([ROOT/'audit_data_similarity.py',ROOT/'resultados/audit_perceptual_review.json',ROOT/'resultados/audit_perceptual_candidates_d16.json'])
    report={'all_passed':all(c['passed'] for c in checks),'check_count':len(checks),'failed_count':sum(not c['passed'] for c in checks),'checks':checks,'metrics':metrics,'method':'Independent file/RGB/label and greedy matching audit; does not import executor modules, load model weights or execute inference/training. Native AP checked for internal consistency only.','source_sha256':{p.relative_to(ROOT).as_posix():sha(p) for p in sorted(sources)},'audit_script_sha256':sha(Path(__file__))}
    save(ROOT/'AUDITORIA_INDEPENDENTE.json',report)
    print(json.dumps({'all_passed':report['all_passed'],'check_count':len(checks),'failed':[c for c in checks if not c['passed']],'source_hash_count':len(sources),'fixed_micro':[{'confidence':r['confidence'],**r['micro']} for r in independent]},indent=2))
    if not report['all_passed']:raise SystemExit(1)

if __name__=='__main__':main()
