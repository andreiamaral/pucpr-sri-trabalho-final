"""Pure-stdlib Mamdani inference with documented numerical centroid."""
import math

LINEAR={
    'input_universe':[0.,4.], 'output_universe':[0.,.15], 'output_grid_points':301,
    'input_memberships':{'very_near':['trap',0.,0.,.03,.10],'near':['tri',.03,.15,.35],'far':['trap',.15,.50,4.,4.]},
    'output_memberships':{'slow':['tri',0.,.02,.04],'medium':['tri',.03,.065,.10],'fast':['trap',.09,.15,.15,.15]},
    'rules':[['very_near','slow'],['near','medium'],['far','fast']],
    'operators':{'implication':'minimum','aggregation':'maximum','defuzzification':'trapezoidal integration of membership and x*membership on a fixed grid; moment/area'}}
ANGULAR={
    'input_universe':[-math.pi,math.pi], 'output_universe':[-.8,.8], 'output_grid_points':401,
    'input_memberships':{'negative_big':['trap',-math.pi,-math.pi,-.6,-.15],'negative':['tri',-.6,-.15,0.],'zero':['tri',-.15,0.,.15],'positive':['tri',0.,.15,.6],'positive_big':['trap',.15,.6,math.pi,math.pi]},
    'output_memberships':{'negative_fast':['trap',-.8,-.8,-.65,-.4],'negative_slow':['tri',-.5,-.25,0.],'zero':['tri',-.08,0.,.08],'positive_slow':['tri',0.,.25,.5],'positive_fast':['trap',.4,.65,.8,.8]},
    'rules':[['negative_big','negative_fast'],['negative','negative_slow'],['zero','zero'],['positive','positive_slow'],['positive_big','positive_fast']],
    'operators':{'implication':'minimum','aggregation':'maximum','defuzzification':'trapezoidal integration of membership and x*membership on a fixed grid; moment/area'}}

def membership(x,spec):
    if spec[0]=='tri':a,b,d=spec[1:];c=b
    else:a,b,c,d=spec[1:]
    if x<a or x>d:return 0.
    if b<=x<=c:return 1.
    if a<=x<b:return (x-a)/(b-a)
    if c<x<=d:return (d-x)/(d-c)
    return 0.

class FuzzySystem:
    def __init__(self,cfg):
        self.cfg=cfg;lo,hi=cfg['output_universe'];n=cfg['output_grid_points'];self.grid=[lo+(hi-lo)*i/(n-1) for i in range(n)]
        self.outputs={name:[membership(x,spec) for x in self.grid] for name,spec in cfg['output_memberships'].items()}
    def reset(self):pass # Stateless inference; common controller terminal API.
    def update(self,error,dt,enabled=True):
        if not math.isfinite(error):raise ValueError('Nonfinite Fuzzy input')
        lo,hi=self.cfg['input_universe'];value=max(lo,min(hi,error));mu={name:membership(value,spec) for name,spec in self.cfg['input_memberships'].items()}
        aggregate=[0.]*len(self.grid);rules=[]
        for index,(antecedent,consequent) in enumerate(self.cfg['rules']):
            strength=mu[antecedent];rules.append({'rule_index':index,'if':antecedent,'then':consequent,'activation':strength})
            aggregate=[max(a,min(strength,b)) for a,b in zip(aggregate,self.outputs[consequent])]
        area=moment=0.
        for x0,x1,m0,m1 in zip(self.grid,self.grid[1:],aggregate,aggregate[1:]):
            width=x1-x0;area+=width*(m0+m1)/2;moment+=width*(x0*m0+x1*m1)/2
        if area<=1e-15:raise ValueError('No activated output area; no proportional fallback')
        centroid=moment/area;output=max(self.cfg['output_universe'][0],min(self.cfg['output_universe'][1],centroid)) if enabled else 0.
        return {'error':error,'dt':dt,'fuzzified_input':value,'input_clamped':value!=error,'memberships':mu,'rules':rules,'aggregate_area':area,'aggregate_first_moment':moment,'defuzzified_output':centroid,'output':output,'gate_enabled':enabled,'grid_points':len(self.grid)}
