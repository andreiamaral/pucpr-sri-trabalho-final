"""Select actual world <- frame tf2 observations for the teaching figure."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
source = ROOT/'resultados/lookups.json'
rows = json.loads(source.read_text(encoding='utf-8'))
labels = {
    'identity_planar': ('A · posição inicial', 'Base (0; 0; 0,16 m) · yaw 0°'),
    'translation': ('B · translação', 'Base (1; −0,5; 0,16 m) · yaw 0°'),
    'yaw_90': ('C · rotação', 'Base (1; −0,5; 0,16 m) · yaw +90°'),
}
expected = {'base_link', 'base_footprint', 'lidar_link', 'wheel_fl_link',
            'wheel_fr_link', 'wheel_rl_link', 'wheel_rr_link'}
poses = []
for case, (label, subtitle) in labels.items():
    selected = [r for r in rows if r['pose_case'] == case and r['target_frame'] == 'world']
    assert len(selected) == 7 and {r['source_frame'] for r in selected} == expected
    stamps = {json.dumps(r['query_stamp'], sort_keys=True) for r in selected}
    assert len(stamps) == 1
    points = {}
    for r in selected:
        assert r['passed'] and r['returned_stamp'] == r['query_stamp']
        observed = r['observed_transform']
        points[r['source_frame']] = {'xyz': observed['translation'],
                                    'quaternion_xyzw': observed['quaternion_xyzw']}
    poses.append({'label': label, 'subtitle': subtitle, 'case': case,
                  'query_stamp': selected[0]['query_stamp'], 'points': points})
result = {'source': source.relative_to(ROOT).as_posix(),
          'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
          'selection': 'observed_transform, target_frame=world; same query/returned timestamp per pose',
          'poses': poses}
(ROOT/'plot_manifest.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
print('Manifesto gerado com 21 origens medidas em 3 poses.')
