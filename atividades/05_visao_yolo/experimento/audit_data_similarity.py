"""Perceptual candidate screening, never model inference or a proof of independence."""
from pathlib import Path
from PIL import Image
import argparse,hashlib,json
ROOT=Path(__file__).resolve().parent
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--distance',type=int,default=16);args=parser.parse_args()
    path=ROOT/'resultados/dataset_inventory_original.json';inventory=json.loads(path.read_text());records=[]
    for record in inventory['images']:
        with Image.open(ROOT/record['image_path']) as image:
            grey=image.convert('L').resize((17,16),Image.Resampling.LANCZOS)
            pixels=grey.tobytes();bits=0  # grayscale byte order; works with Pillow 10 and 13
        for y in range(16):
            for x in range(16):bits=(bits<<1)|(pixels[y*17+x]>pixels[y*17+x+1])
        records.append((record,bits))
    candidates=[]
    for i,(a,ha) in enumerate(records):
        for b,hb in records[i+1:]:
            if a['split']==b['split']:continue
            distance=(ha^hb).bit_count()
            if distance<=args.distance:candidates.append({'a':a['image_path'],'b':b['image_path'],'hamming_distance_256_bits':distance})
    result={'method':'256-bit horizontal difference hash after grayscale LANCZOS resize 17x16. Different-split candidates only. Visual review is required; this heuristic does not establish scene independence.','maximum_hamming_distance':args.distance,'inventory_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'image_count':len(records),'candidate_count':len(candidates),'candidates':sorted(candidates,key=lambda row:(row['hamming_distance_256_bits'],row['a'],row['b']))}
    out=ROOT/f'resultados/audit_perceptual_candidates_d{args.distance:02d}.json';out.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
