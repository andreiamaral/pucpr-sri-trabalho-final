"""Pre-run rule coverage/sign checks; this is not a robot experiment."""
from pathlib import Path
import json,math
from fuzzy_engine import FuzzySystem,LINEAR,ANGULAR
ROOT=Path(__file__).resolve().parents[1]
def main():
    linear,angular=FuzzySystem(LINEAR),FuzzySystem(ANGULAR)
    distances=[i*.004 for i in range(1001)];angles=[-math.pi+2*math.pi*i/1000 for i in range(1001)]
    l=[linear.update(x,.02) for x in distances];a=[angular.update(x,.02) for x in angles]
    checks={'linear_universe_covered':all(r['aggregate_area']>0 for r in l),'angular_universe_covered':all(r['aggregate_area']>0 for r in a),'linear_bounds':all(0<=r['output']<=.15 for r in l),'angular_bounds':all(abs(r['output'])<=.8 for r in a),'angular_sign':all(x*r['output']>=-1e-14 for x,r in zip(angles,a)),'zero_heading_zero_output':abs(angular.update(0.,.02)['output'])<1e-14,'linear_monotone_grid':all(y['output']>=x['output']-1e-12 for x,y in zip(l,l[1:]))}
    result={'all_passed':all(checks.values()),'checks':checks,'linear_output_extrema':[min(r['output'] for r in l),max(r['output'] for r in l)],'angular_output_extrema':[min(r['output'] for r in a),max(r['output'] for r in a)],'linear_grid_step':.0005,'angular_grid_step':.004,'scope':'static inference coverage/sign test, not stability proof'}
    (ROOT/'resultados/inference_contract_checks.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    return 0 if result['all_passed'] else 1
if __name__=='__main__':raise SystemExit(main())
