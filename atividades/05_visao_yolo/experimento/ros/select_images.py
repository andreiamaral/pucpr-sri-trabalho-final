"""Fix ROS/visual sample by file hash, without loading a model or predictions."""
from pathlib import Path
import argparse,datetime,hashlib,json,shutil
ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--reviewed-manifest',action='store_true');args=parser.parse_args()
    destination=ROOT/'ros/selection.json'
    if destination.exists() and not args.reviewed_manifest:raise FileExistsError('Preserve frozen image selection')
    source=ROOT/'resultados/dataset_manifest_selected.json';manifest=json.loads(source.read_text(encoding='utf-8'))
    records=sorted((r for r in manifest['images'] if r['split']=='test'),key=lambda r:(r['image_sha256'],r['image_path']))[:12]
    if len(records)!=12:raise ValueError('At least 12 held-out images required')
    rows=[]
    for r in records:
        path=ROOT/r['image_path']
        if sha(path)!=r['image_sha256']:raise ValueError('Image does not match manifest')
        rows.append({'path':r['image_path'],'sha256':r['image_sha256'],'width':r['width'],'height':r['height']})
    result={'selected_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'manifest_sha256':sha(source),'rule':'First 12 selected test images ordered lexicographically by (image SHA-256, path). No predictions consulted. First 6 also used for the annotated error figure.','images':rows}
    if args.reviewed_manifest:
        previous=json.loads(destination.read_text(encoding='utf-8'));backup=ROOT/'ros/selection_v1_before_similarity_review.json'
        if previous['images']!=rows:raise ValueError('Review changed the frozen test images')
        if backup.exists():raise FileExistsError('Prior revision already preserved')
        shutil.copy2(destination,backup)
        result.update(initial_selection_utc=previous['selected_utc'],previous_selection_sha256=sha(backup),revision_reason='Seven training images excluded after pretraining perceptual review. Same 12 test images; only selected manifest reference changes. No model execution yet.')
    destination.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8');print(json.dumps(result,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
