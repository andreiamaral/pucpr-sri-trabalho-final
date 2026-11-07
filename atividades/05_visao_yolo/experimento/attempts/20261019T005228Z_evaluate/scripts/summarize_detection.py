#!/usr/bin/env python3
"""Consolidate completed training/test evidence without changing any prediction."""
import csv,hashlib,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

def read(relative):return json.loads((ROOT/relative).read_text(encoding='utf-8-sig'))
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    protocol=read('resultados/predeclared_protocol.json');manifest=read('resultados/dataset_manifest_selected.json');training=read('resultados/training_selection.json');evaluation=read('resultados/evaluation_selection.json');fixed=read('resultados/contagens/metrics.json');native=read(evaluation['native_metrics_path']);environment=read('resultados/environment_ready.json')
    train_run=ROOT/training['attempt'];eval_run=ROOT/evaluation['attempt'];execution=json.loads((train_run/'execution.json').read_text());eval_execution=json.loads((eval_run/'execution.json').read_text());structure=json.loads((train_run/'model_training_structure.json').read_text());epochs=json.loads((train_run/'epoch_timings.json').read_text());predictions=[json.loads(line) for line in (ROOT/evaluation['predictions_path']).read_text().splitlines() if line]
    checks=[]
    def check(name,value):checks.append({'name':name,'passed':bool(value)})
    check('training_completed',execution['status']=='complete' and training['completed_epochs']==protocol['train']['epochs'])
    check('evaluation_completed',eval_execution['status']=='complete')
    check('selected_dataset_hash',sha(ROOT/'resultados/dataset_manifest_selected.json')==protocol['dataset_manifest_sha256'])
    check('selected_checkpoint_hash',sha(ROOT/'models/fine_tuned_best.pt')==training['best_sha256']==evaluation['weights_sha256'])
    check('cuda_actual_model_device',structure['device']=='cuda:0' and all(row['device']=='cuda:0' for row in epochs))
    check('finite_native_metrics',all(isinstance(value,(int,float)) and math.isfinite(value) for value in native['results_dict'].values()))
    expected={row['image_path'] for row in manifest['images'] if row['split']=='test'}
    check('heldout_prediction_coverage',len(predictions)==len(expected) and {row['image_path'] for row in predictions}==expected)
    check('fixed_threshold_contract',[row['confidence_threshold'] for row in fixed['thresholds']]==protocol['evaluation']['fixed_confidence_thresholds'])
    check('training_precedes_evaluation',execution['finished_utc']<=eval_execution['started_utc'])
    result={'exercise':'A06-1 / SRI6 educational custom detector','execution_complete':all(c['passed'] for c in checks),'checks':checks,'dataset_counts':{split:sum(row['split']==split for row in manifest['images']) for split in ['train','val','test']},'classes':manifest['classes'],'model':'YOLO12n COCO pretrained, fine-tuned on selected Construction-PPE train split','training':{'attempt':training['attempt'],'epochs':training['completed_epochs'],'elapsed_s':execution['elapsed_s'],'imgsz':protocol['train']['imgsz'],'batch':protocol['train']['batch'],'seed':protocol['seed'],'best_sha256':training['best_sha256'],'trainable_parameters':structure['parameters_trainable'],'frozen_parameters':structure['frozen_parameters'],'max_cuda_memory_allocated_bytes':execution['cuda_max_allocated_bytes']},'native_test':native['results_dict'],'native_ap_class_indices':native['ap_class_index'],'fixed_threshold_metrics':fixed['thresholds'],'evaluation':{'attempt':evaluation['attempt'],'elapsed_s':eval_execution['elapsed_s'],'test_images':len(predictions),'post_nms_predictions_conf_ge_001':sum(len(row['predictions']) for row in predictions),'conf_floor':.001,'nms_iou':protocol['inference']['iou'],'max_det':protocol['inference']['max_det'],'predictions_path':evaluation['predictions_path']},'runtime':environment,'limitations':['Small public dataset; no guarantee of independence from COCO pretraining or between related construction scenes.','Native package AP and optimized operating-point precision/recall differ from independently counted fixed-threshold metrics.','Twenty-epoch educational fine-tuning, not an optimized or safety-certified PPE detector.','No personal photos, webcam or recognition of individual identity.']}
    (ROOT/'resultados/summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps({'execution_complete':result['execution_complete'],'checks':checks,'native_test':result['native_test'],'counts':result['dataset_counts']},indent=2))

if __name__=='__main__':main()
