"""Figures made only from preserved hybrid-controller simulation records."""
from pathlib import Path
import hashlib,json,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle,Polygon,Patch

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'resultados'
SOURCES={}
COLORS={'PID':'#0072B2','AVOID':'#D55E00','STOP':'#777777'}
LABELS={'free':'Percurso livre','avoid_left':'Desvio à esquerda','avoid_right':'Desvio à direita','scan_loss':'Perda do LiDAR','odom_loss':'Perda da odometria','short_timeout':'Tempo limite'}

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p,lines=False):
    SOURCES[p.relative_to(ROOT).as_posix()]=sha(p)
    txt=p.read_text(encoding='utf-8')
    return [json.loads(s) for s in txt.splitlines() if s.strip()] if lines else json.loads(txt)
def pt(x,n=2):return f'{x:.{n}f}'.replace('.',',')
def style(ax):
    ax.grid(color='#D7DCE2',lw=.55,alpha=.8);ax.set_axisbelow(True)
    ax.spines[['top','right']].set_visible(False)
def save(fig,name,files):
    for ext in ('png','svg'):
        p=OUT/f'{name}.{ext}';fig.savefig(p,dpi=180,facecolor='white',bbox_inches='tight')
        files.append({'path':p.relative_to(ROOT).as_posix(),'sha256':sha(p)})
    plt.close(fig)
def mode(row):
    if row.get('state') in ('SETTLING','ARRIVED','TIMEOUT','ODOM_STALE','SCAN_STALE','WARMUP'):return 'STOP'
    value=row.get('mode',row.get('state',''))
    return 'AVOID' if 'AVOID' in value or 'FUZZY' in value else ('PID' if 'PID' in value or value in ('TRACK','TURN','DRIVE') else 'STOP')
def load(folder):
    cfg=read(folder/'scenario.json');origin=read(folder/'odom_origin.json')
    truth=read(folder/'truth_native.jsonl',True)
    steps=read(folder/'hybrid_steps.jsonl',True)
    commands=read(folder/'commands.jsonl',True);events=read(folder/'events.jsonl',True)
    summary=read(folder/'controller_summary.json')
    a=origin['truth_world_yaw'];c,s=math.cos(a),math.sin(a);rot=np.array([[c,s],[-s,c]])
    start=np.array(origin['truth_world_position'][:2]);world=np.array([[r['x'],r['y']] for r in truth])
    xy=(world-start)@rot.T;target=np.array(cfg['target_odom_xy']);tt=np.array([r['t_sim'] for r in truth])
    st=np.array([r['t_sim'] for r in steps]);sm=np.array([mode(r) for r in steps])
    idx=np.clip(np.searchsorted(st,tt,side='right')-1,0,len(st)-1)
    return dict(cfg=cfg,origin=origin,truth=truth,steps=steps,commands=commands,events=events,summary=summary,
        xy=xy,t=tt,t0=st[0],rho=np.linalg.norm(xy-target,axis=1),mode=sm[idx],rot=rot,start=start)

def main():
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.titlesize':12,'axes.labelsize':10,'legend.fontsize':9,'svg.fonttype':'none'})
    selected=read(OUT/'selected_runs.json')
    data={n:load(ROOT/p) for n,p in selected.items()};files=[]
    nominal=[n for n,d in data.items() if d['summary']['terminal']=='ARRIVED']
    assert len(nominal)==3, 'Expected three completed nominal scenarios before plotting.'
    fig,axes=plt.subplots(1,3,figsize=(15,5.7),layout='constrained')
    fig.suptitle('TurtleBot3 • PID para a meta, Fuzzy para o desvio',fontsize=18,weight='bold')
    for ax,name in zip(axes,nominal):
        d=data[name];xy=d['xy'];target=np.array(d['cfg']['target_odom_xy']);bounds=[*xy,target,[0,0]]
        for obstacle in d['cfg'].get('obstacles',[]):
            cx,cy=obstacle['center'][:2];sx,sy=obstacle['size'][:2]
            p=np.array([[cx-sx/2,cy-sy/2],[cx+sx/2,cy-sy/2],[cx+sx/2,cy+sy/2],[cx-sx/2,cy+sy/2]])
            p=(p-d['start'])@d['rot'].T;bounds.extend(p)
            ax.add_patch(Polygon(p,facecolor='#B0B0B0',edgecolor='#555555',lw=1))
        segments=np.stack((xy[:-1],xy[1:]),axis=1)
        ax.add_collection(LineCollection(segments,colors=[COLORS[m] for m in d['mode'][:-1]],lw=2.1,zorder=3))
        ax.scatter([0],[0],color='#222222',s=26,zorder=5);ax.scatter(*target,color='#222222',marker='x',s=70,lw=1.7,zorder=5)
        ax.add_patch(Circle(target,.035,fill=False,color='#777777',lw=1))
        for index in np.linspace(0,len(xy)-1,7,dtype=int):
            ax.add_patch(Circle(xy[index],.12,fill=False,color='#888888',alpha=.35,lw=.8))
        ax.scatter(xy[-1,0],xy[-1,1],facecolors='none',edgecolors='#222222',s=50,zorder=6)
        b=np.array(bounds);middle=(b.min(axis=0)+b.max(axis=0))/2;half=max(np.ptp(b,axis=0))/2+.20
        ax.set(xlim=(middle[0]-half,middle[0]+half),ylim=(middle[1]-half,middle[1]+half),xlabel='x alinhado a odom (m)',ylabel='y alinhado a odom (m)',title=LABELS.get(name,name))
        ax.set_aspect('equal',adjustable='box');style(ax)
        ax.text(.03,.97,f'Erro final: {pt(100*d["rho"][-1])} cm',transform=ax.transAxes,va='top',bbox={'facecolor':'white','edgecolor':'#DDDDDD'})
    axes[0].legend(handles=[Patch(color=COLORS['PID'],label='PID'),Patch(color=COLORS['AVOID'],label='Fuzzy / desvio'),Patch(color=COLORS['STOP'],label='Parada / espera')],loc='lower left')
    fig.supxlabel('Posição observada no simulador. Círculos mostram a envoltória conservadora de raio 0,12 m em poses amostradas; não representam medições LiDAR.',fontsize=9)
    save(fig,'trajetorias_hibridas',files)
    fig,axes=plt.subplots(3,3,figsize=(15,10),layout='constrained')
    fig.suptitle('Percepção e troca de controlador durante a navegação',fontsize=18,weight='bold')
    for k,name in enumerate(nominal):
        d=data[name];st=d['steps'];t=np.array([r['t_sim']-d['t0'] for r in st])
        ax=axes[0,k]
        for sector,color,label in [('front','#222222','Frente'),('left','#009E73','Esquerda'),('right','#CC79A7','Direita')]:
            values=[r['scan_sectors'][sector] for r in st]
            ax.plot(t,values,color=color,lw=1.15,label=label)
        for key in ('avoid_enter_front_m','avoid_exit_front_m'):
            ax.axhline(d['cfg'][key],color='#888888',ls=':',lw=.8)
        ax.set(title=LABELS.get(name,name),xlabel='Tempo desde o primeiro cálculo (s)',ylabel='Distância LiDAR por setor (m)',ylim=(-.05,3.65));style(ax)
        if k==0:ax.legend(loc='best')
        ax=axes[1,k];m=np.array([mode(r) for r in st]);codes=np.array([{'STOP':0,'PID':1,'AVOID':2}[x] for x in m])
        ax.step(t,codes,where='post',color='#222222',lw=1.4)
        for label,code in [('PID',1),('AVOID',2)]:
            ax.fill_between(t,0,codes,where=m==label,step='post',color=COLORS[label],alpha=.23)
        ax.set(yticks=[0,1,2],yticklabels=['Parada','PID','Fuzzy'],ylim=(-.15,2.3),xlabel='Tempo desde o primeiro cálculo (s)',ylabel='Controlador ativo');style(ax)
        ax=axes[2,k];mask=d['t']>=d['t0']
        ax.plot(d['t'][mask]-d['t0'],d['rho'][mask],color='#0072B2',lw=1.5,label='Observado no simulador')
        ax.plot(t,[r['rho'] for r in st],color='#777777',ls='--',lw=1,label='Calculado em odom')
        ax.axhline(.035,color='#555555',ls=':',lw=.8,label='Tolerância em odom: 3,5 cm')
        ax.set(xlabel='Tempo desde o primeiro cálculo (s)',ylabel='Distância ao alvo (m)',ylim=(-.05,None));style(ax)
        if k==0:ax.legend(loc='best')
    fig.supxlabel('Linhas pontilhadas: limiares frontais de entrada/saída. O corredor até a meta e a persistência também condicionam a troca. Distância LiDAR ≠ folga do corpo.',fontsize=9)
    save(fig,'percepcao_e_estados',files)
    fig,axes=plt.subplots(2,3,figsize=(15,8.4),layout='constrained')
    fig.suptitle('Parada após perda de percepção, odometria ou tempo limite',fontsize=18,weight='bold')
    for k,name in enumerate(['scan_loss','odom_loss','short_timeout']):
        d=data[name];commands=[r for r in d['commands'] if r['clock_sim_s'] is not None];ct=[r['clock_sim_s'] for r in commands]
        ax=axes[0,k];ax.step(ct,[r['v'] for r in commands],where='post',color='#222222',ls='--',label='Comando linear')
        speed=[math.hypot(r['velocity_world'][0],r['velocity_world'][1]) for r in d['truth']]
        ax.plot(d['t'],speed,color='#D55E00',lw=1.5,label='Velocidade XY observada')
        ax.axvline(d['summary']['terminal_clock'],color='#0072B2',ls='-.',lw=1,label='Último clock no terminal')
        ax.axhline(.005,color='#777777',ls=':',lw=.7)
        ax.set(title=LABELS[name]+' • '+d['summary']['terminal'],xlabel='Tempo simulado absoluto (s)',ylabel='Velocidade (m/s)',ylim=(-.005,.165));style(ax)
        if k==0:ax.legend(loc='best')
        ax=axes[1,k];ax.plot(d['t'],d['rho'],color='#D55E00',lw=1.5)
        ax.axvline(d['summary']['terminal_clock'],color='#0072B2',ls='-.',lw=1)
        ax.set(title='Interrupção antes da chegada',xlabel='Tempo simulado absoluto (s)',ylabel='Distância observada ao alvo (m)',ylim=(0,None));style(ax)
    fig.supxlabel('Comando zero e imobilidade são eventos diferentes. A referência de clock recebido inclui diferenças de transporte e agendamento.',fontsize=10)
    save(fig,'paradas_hibridas',files)
    SOURCES[Path(__file__).name]=sha(Path(__file__))
    (ROOT/'plot_manifest.json').write_text(json.dumps({'method':'Raw native poses aligned to odom origin; mode colors from recorded controller steps.','sources_sha256':SOURCES,'outputs':files},ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({'figures':len(files),'sources':len(SOURCES)}))

if __name__=='__main__':main()
