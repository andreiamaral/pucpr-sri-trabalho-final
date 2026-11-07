#!/usr/bin/env python3
"""Keep audited original splits; text manifests reference existing images in place."""
import argparse,collections,datetime as dt,hashlib,json,shutil
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--exclusions',type=Path);args=parser.parse_args()
    source=ROOT/'resultados/dataset_inventory_original.json';data=json.loads(source.read_text());target=ROOT/'resultados/dataset_manifest_selected.json'
    exclusions=[] if args.exclusions is None else json.loads(args.exclusions.read_text())['excluded_images']
    excluded_paths={row['image_path'] for row in exclusions}
    if excluded_paths-{row['image_path'] for row in data['images'] if row['split']=='train'}:raise ValueError('Only explicitly reviewed training images may be excluded here')
    if target.exists():
        if not exclusions:raise FileExistsError('Selected manifest already frozen')
        if (ROOT/'attempts').exists() and any((ROOT/'attempts').iterdir()):raise RuntimeError('Cannot revise dataset after experiment starts')
        history=ROOT/'resultados/protocol_history';history.mkdir(exist_ok=True)
        for path in [target,ROOT/'datasets/selected.yaml',ROOT/'datasets/train.txt',ROOT/'datasets/val.txt',ROOT/'datasets/test.txt']:
            destination=history/('v1_'+path.name)
            if destination.exists():raise FileExistsError(destination)
            shutil.copy2(path,destination)
    if data['errors'] or data['label_boxes_extending_outside_image']:raise RuntimeError('Labels need review before selection')
    if any(value['cross_split_groups'] for value in data['overlaps'].values()):raise RuntimeError('Split overlap needs review before selection')
    selected={'selected_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'revision':2 if exclusions else 1,'dataset':'Construction-PPE','classes':data['classes'],'selection_policy':'Original split membership retained; three visually confirmed near-duplicates and four conservatively identified scene-correlated training images excluded before any model execution. All original files, validation and test retained.' if exclusions else 'All original train/val/test images preserved after zero exact byte/RGB/filename-family overlaps; no resplitting or purging','excluded_images':exclusions,'source_inventory_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'source_inventory_path':source.relative_to(ROOT).as_posix(),'limitations':['No guarantee against related scenes or near-duplicates not captured by exact hashes/filename/perceptual heuristic.','Pretraining provenance is COCO; absence of overlap with its source images was not exhaustively established.'],'images':[row for row in data['images'] if row['image_path'] not in excluded_paths]}
    target.write_text(json.dumps(selected,indent=2,allow_nan=False)+'\n')
    dataset_root=ROOT/'datasets'
    for split in ['train','val','test']:
        lines=['./'+str((ROOT/row['image_path']).relative_to(dataset_root)).replace('\\','/') for row in selected['images'] if row['split']==split]
        (dataset_root/f'{split}.txt').write_text('\n'.join(lines)+'\n')
    yaml={'path':str(dataset_root.resolve()),'train':'train.txt','val':'val.txt','test':'test.txt','names':selected['classes']}
    (dataset_root/'selected.yaml').write_text(json.dumps(yaml,indent=2)+'\n')
    print(json.dumps({'selected':target.relative_to(ROOT).as_posix(),'counts':dict(collections.Counter(row['split'] for row in selected['images'])),'sha256':hashlib.sha256(target.read_bytes()).hexdigest()},indent=2))

if __name__=='__main__':main()
