import math
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def clip(x,a,b):return max(a,min(b,x))

class PID:
    def __init__(self,cfg,angular=False):self.cfg=cfg;self.angular=angular;self.reset()
    def reset(self):self.integral=0.;self.filtered=0.;self.previous=None
    def update(self,error,dt,enabled=True):
        cfg=self.cfg;before=self.integral
        delta=0. if self.previous is None else (wrap(error-self.previous) if self.angular else error-self.previous)
        raw=delta/dt;beta=dt/(cfg['derivative_tau_s']+dt)
        filtered=0. if self.previous is None else self.filtered+beta*(raw-self.filtered)
        p=cfg['kp']*error;d=cfg['kd']*filtered
        candidate_unbounded=before+error*dt
        candidate=clip(candidate_unbounded,-cfg['integral_limit'],cfg['integral_limit'])
        candidate_sum=p+cfg['ki']*candidate+d
        if not enabled:after=before;reason='gate_frozen'
        elif candidate_sum>cfg['output_max'] and error>0:after=before;reason='saturation_high'
        elif candidate_sum<cfg['output_min'] and error<0:after=before;reason='saturation_low'
        else:after=candidate;reason='integral_limit' if candidate!=candidate_unbounded else 'integrated'
        i=cfg['ki']*after;total=p+i+d;output=clip(total,cfg['output_min'],cfg['output_max']) if enabled else 0.
        self.integral=after;self.filtered=filtered;self.previous=error
        return {'error':error,'dt':dt,'p':p,'i':i,'d':d,'integral_before':before,'integral_candidate_unbounded':candidate_unbounded,'integral_candidate':candidate,'integral_after':after,'derivative_raw':raw,'derivative_filtered':filtered,'filter_beta':beta,'candidate_sum':candidate_sum,'sum':total,'output':output,'saturated':total<cfg['output_min'] or total>cfg['output_max'],'antiwindup':reason,'enabled':enabled}

