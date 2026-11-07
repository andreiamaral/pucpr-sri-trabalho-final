#!/usr/bin/env python3
"""Audit bytes, RGB pixels, labels and filename-family overlap before training."""
import collections,datetime as dt,hashlib,json,math,re
from pathlib import Path
from PIL import Image

ROOT=Path(__file__).resolve().parents[1]
NAMES=['helmet','gloves','vest','boots','goggles','none','Person','no_helmet','no_goggle','no_gloves','no_boots']
IMAGE_EXT={'.jpg','.jpeg','.png','.bmp','.webp'}

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def duplicate_groups(records,key):
    groups=collections.defaultdict(list)
    for record in records:groups[record[key]].append(record)
    return [{'key':value,'splits':sorted({r['split'] for r in members}),'members':[r['image_path'] for r in members]} for value,members in groups.items() if len(members)>1]

def main():
    original=ROOT/'datasets/original';records=[];errors=[]
    for path in sorted(original.rglob('*')):
        if path.suffix.lower() not in IMAGE_EXT:continue
        parts=path.relative_to(original).parts
        if 'images' not in parts:raise ValueError(f'Unexpected image location: {path}')
        index=parts.index('images');split=parts[index+1]
        if split not in ['train','val','test']:raise ValueError(f'Unexpected split: {split}')
        label=original/Path(*parts[:index],'labels',*parts[index+1:]);label=label.with_suffix('.txt')
        image=Image.open(path);image.load();rgb=image.convert('RGB');width,height=rgb.size
        pixels=hashlib.sha256(f'RGB:{width}x{height}:'.encode()+rgb.tobytes()).hexdigest()
        stem=path.stem;family=re.split(r'\.rf\.',stem,maxsplit=1)[0]
        labels=[]
        if not label.exists():errors.append({'path':path.relative_to(ROOT).as_posix(),'reason':'missing_label'})
        else:
            for lineno,line in enumerate(label.read_text().splitlines(),1):
                if not line.strip():continue
                try:
                    fields=[float(v) for v in line.split()]
                    if len(fields)!=5 or not all(math.isfinite(v) for v in fields):raise ValueError('not five finite fields')
                    cls,x,y,w,h=fields
                    if cls!=int(cls) or not 0<=cls<len(NAMES) or not 0<=x<=1 or not 0<=y<=1 or not 0<w<=1 or not 0<h<=1:raise ValueError('invalid class or normalized xywh')
                    labels.append({'class_id':int(cls),'xywh_normalized':[x,y,w,h],'xyxy_pixels':[(x-w/2)*width,(y-h/2)*height,(x+w/2)*width,(y+h/2)*height],'extends_outside_image':x-w/2< -1e-6 or x+w/2>1+1e-6 or y-h/2< -1e-6 or y+h/2>1+1e-6})
                except ValueError as exc:errors.append({'path':label.relative_to(ROOT).as_posix(),'line':lineno,'reason':str(exc)})
        records.append({'image_path':path.relative_to(ROOT).as_posix(),'label_path':label.relative_to(ROOT).as_posix(),'split':split,'image_sha256':sha(path),'label_sha256':sha(label) if label.exists() else None,'rgb_sha256':pixels,'source_family':family,'width':width,'height':height,'image_bytes':path.stat().st_size,'format':image.format,'labels':labels,'class_counts':dict(collections.Counter(str(v['class_id']) for v in labels))})
    overlaps={}
    for key in ['image_sha256','rgb_sha256','source_family']:
        groups=duplicate_groups(records,key);overlaps[key]={'all_duplicate_groups':groups,'cross_split_groups':[group for group in groups if len(group['splits'])>1]}
    counts={split:{'images':sum(r['split']==split for r in records),'boxes':sum(len(r['labels']) for r in records if r['split']==split),'class_counts':dict(collections.Counter(str(label['class_id']) for r in records if r['split']==split for label in r['labels']))} for split in ['train','val','test']}
    result={'checked_utc':dt.datetime.now(dt.timezone.utc).isoformat(),'dataset':'Construction-PPE original archive','classes':NAMES,'splits':counts,'errors':errors,'label_boxes_extending_outside_image':sum(label['extends_outside_image'] for r in records for label in r['labels']),'filename_family_rule':'stem prefix before .rf.; conservative filename provenance heuristic, not proof of source scene independence','overlaps':overlaps,'images':records}
    (ROOT/'resultados/dataset_inventory_original.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps({'splits':counts,'errors':errors,'outside_boxes':result['label_boxes_extending_outside_image'],'cross_split_duplicate_groups':{k:len(v['cross_split_groups']) for k,v in overlaps.items()},'all_groups':{k:len(v['all_duplicate_groups']) for k,v in overlaps.items()},'image_bytes':sum(r['image_bytes'] for r in records)},indent=2))

if __name__=='__main__':main()
