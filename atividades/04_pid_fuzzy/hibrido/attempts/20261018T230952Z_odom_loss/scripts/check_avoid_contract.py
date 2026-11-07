from pathlib import Path
import json,math
from avoid_engine import AvoidFuzzy,MODEL
ROOT=Path(__file__).resolve().parents[1]
engine=AvoidFuzzy(MODEL);pairs=[(.12+i*3.38/40,.12+j*3.38/40) for i in range(41) for j in range(41)]
results=[engine.infer(front,side) for front,side in pairs]
checks={'all_areas_positive':all(r[c]['area']>0 for r in results for c in ['linear','angular']),
        'linear_within_limit':all(0<=r['linear']['defuzzified']<=.10 for r in results),
        'angular_within_limit':all(-.5<=r['angular']['defuzzified']<=.65 for r in results),
        'blocked_turns_away':all(engine.infer(.2,s)['angular']['defuzzified']>0 for s in [.12,.48,1.,3.5]),
        'clear_far_seeks_obstacle':engine.infer(3.,2.)['angular']['defuzzified']<0,
        'clear_close_turns_away':engine.infer(3.,.2)['angular']['defuzzified']>0}
for label,values in [('nan',(float('nan'),.5)),('infinity',(.5,float('inf')))]:
    try:engine.infer(*values);checks[label+'_rejected']=False
    except ValueError:checks[label+'_rejected']=True
doc={'all_passed':all(checks.values()),'checks':checks,'grid_pairs':len(pairs),'linear_extrema':[min(r['linear']['defuzzified'] for r in results),max(r['linear']['defuzzified'] for r in results)],'angular_extrema':[min(r['angular']['defuzzified'] for r in results),max(r['angular']['defuzzified'] for r in results)],'scope':'static inference check, not navigation or stability proof'}
(ROOT/'resultados/inference_contract_checks.json').write_text(json.dumps(doc,indent=2)+'\n');print(json.dumps(doc,indent=2))
raise SystemExit(0 if doc['all_passed'] else 1)
