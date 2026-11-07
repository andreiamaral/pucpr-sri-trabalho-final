"""Mamdani min implication / max aggregation, numerical centroid."""
import math
MODEL={
 'input_memberships':{
   'front':{'blocked':['trap',.12,.12,.40,.70],'clear':['trap',.50,.90,3.5,3.5]},
   'side':{'close':['trap',.12,.12,.30,.42],'ideal':['tri',.30,.48,.70],'far':['trap',.48,.80,3.5,3.5]}},
 'linear':{'universe':[0.,.10],'grid_points':201,'outputs':{'slow':['tri',0.,.015,.03],'medium':['tri',.02,.045,.07],'fast':['trap',.06,.09,.10,.10]},
   'rules':[{'if':[['front','blocked']],'then':'slow'},{'if':[['front','clear'],['side','close']],'then':'medium'},{'if':[['front','clear'],['side','ideal']],'then':'fast'},{'if':[['front','clear'],['side','far']],'then':'medium'}]},
 'angular':{'universe':[-.50,.65],'grid_points':461,'outputs':{'toward_slow':['tri',-.50,-.30,-.10],'zero':['tri',-.10,0.,.10],'away_slow':['tri',.10,.30,.50],'away_fast':['trap',.40,.60,.65,.65]},
   'rules':[{'if':[['front','blocked']],'then':'away_fast'},{'if':[['front','clear'],['side','close']],'then':'away_slow'},{'if':[['front','clear'],['side','ideal']],'then':'zero'},{'if':[['front','clear'],['side','far']],'then':'toward_slow'}]},
 'convention':'positive angular output means away from obstacle; multiply by locked turn_sign (+left/-right)'}
def mu(x,spec):
    if spec[0]=='tri':a,b,d=spec[1:];c=b
    else:a,b,c,d=spec[1:]
    if x<a or x>d:return 0.
    if b<=x<=c:return 1.
    if a<=x<b:return (x-a)/(b-a)
    if c<x<=d:return (d-x)/(d-c)
    return 0.
class AvoidFuzzy:
    def __init__(self,model):
        self.model=model;self.grids={};self.outputs={}
        for channel in ['linear','angular']:
            spec=model[channel];lo,hi=spec['universe'];n=spec['grid_points'];grid=[lo+(hi-lo)*i/(n-1) for i in range(n)];self.grids[channel]=grid;self.outputs[channel]={name:[mu(x,mf) for x in grid] for name,mf in spec['outputs'].items()}
    def infer(self,front,side):
        if not math.isfinite(front) or not math.isfinite(side):raise ValueError('Nonfinite fuzzy input before clamping')
        inputs={'front':max(.12,min(3.5,front)),'side':max(.12,min(3.5,side))}
        if not all(math.isfinite(v) for v in inputs.values()):raise ValueError('Nonfinite fuzzy input')
        memberships={variable:{name:mu(inputs[variable],mf) for name,mf in terms.items()} for variable,terms in self.model['input_memberships'].items()};result={'inputs':inputs,'memberships':memberships}
        for channel in ['linear','angular']:
            aggregate=[0.]*len(self.grids[channel]);activations=[]
            for index,rule in enumerate(self.model[channel]['rules']):
                strength=min(memberships[variable][term] for variable,term in rule['if']);activations.append({'index':index,'activation':strength,'consequent':rule['then']})
                aggregate=[max(a,min(strength,b)) for a,b in zip(aggregate,self.outputs[channel][rule['then']])]
            area=moment=0.;grid=self.grids[channel]
            for x0,x1,m0,m1 in zip(grid,grid[1:],aggregate,aggregate[1:]):area+=(x1-x0)*(m0+m1)/2;moment+=(x1-x0)*(x0*m0+x1*m1)/2
            if area<=1e-15:raise ValueError('No fuzzy rule area')
            result[channel]={'rules':activations,'area':area,'first_moment':moment,'defuzzified':moment/area}
        return result
