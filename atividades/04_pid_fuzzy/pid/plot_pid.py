"""Generate figures from preserved simulator records, without running the controller."""
from pathlib import Path
import hashlib
import json
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'resultados'
SOURCES = {}
COL = {'odom':'#0072B2', 'truth':'#D55E00', 'p':'#0072B2', 'i':'#009E73', 'd':'#CC79A7', 'cmd':'#222222'}
LABELS = {'straight':'À frente', 'diagonal':'Na diagonal', 'behind':'Atrás do robô',
          'odom_loss':'Perda de odometria', 'short_timeout':'Tempo de missão excedido'}

def read(path, lines=False):
    SOURCES[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    text = path.read_text(encoding='utf-8')
    return [json.loads(line) for line in text.splitlines() if line.strip()] if lines else json.loads(text)

def records(folder):
    cfg = read(folder/'scenario.json')
    origin = read(folder/'odom_origin.json')
    enc = read(folder/'encoders_native.jsonl', True)
    truth = read(folder/'truth_native.jsonl', True)
    steps = read(folder/'pid_steps.jsonl', True)
    commands = read(folder/'commands.jsonl', True)
    events = read(folder/'events.jsonl', True)
    summary = read(folder/'controller_summary.json')
    xy0 = origin['truth_world_position'][:2]
    a = origin['truth_world_yaw']
    c, s = math.cos(a), math.sin(a)
    truth_xy = np.array([[c*(p['x']-xy0[0])+s*(p['y']-xy0[1]),
                         -s*(p['x']-xy0[0])+c*(p['y']-xy0[1])] for p in truth])
    odom_xy = np.array([[p['odom_x'],p['odom_y']] for p in enc])
    return dict(cfg=cfg,origin=origin,enc=enc,truth=truth,steps=steps,commands=commands,
                events=events,summary=summary,truth_xy=truth_xy,odom_xy=odom_xy)

def style(ax):
    ax.grid(True, color='#D7DCE2', linewidth=.55, alpha=.8)
    ax.set_axisbelow(True)
    ax.spines[['top','right']].set_visible(False)

def save(fig, stem, files):
    for ext in ('png','svg'):
        path = OUT/f'{stem}.{ext}'
        fig.savefig(path, dpi=180, facecolor='white', bbox_inches='tight')
        files.append({'path':path.relative_to(ROOT).as_posix(), 'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
    plt.close(fig)

def main():
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.titlesize':12,
                         'axes.labelsize':10,'legend.fontsize':9,'svg.fonttype':'none'})
    chosen = read(OUT/'selected_runs.json')
    data = {name:records(ROOT/rel) for name,rel in chosen.items()}
    files=[]
    fig, axes = plt.subplots(2,3,figsize=(15,9),layout='constrained')
    fig.suptitle('TurtleBot3 • PID de posição em três destinos',fontsize=18,weight='bold')
    for k,name in enumerate(['straight','diagonal','behind']):
        d=data[name]; target=np.array(d['cfg']['target_odom_xy']); ax=axes[0,k]
        a,b=d['odom_xy'],d['truth_xy']
        ax.plot(a[:,0],a[:,1],color=COL['odom'],label='Odometria dos encoders',lw=2)
        ax.plot(b[:,0],b[:,1],color=COL['truth'],label='Posição observada',ls='--',lw=1.6)
        ax.scatter([0],[0],marker='o',color='#555555',s=28,label='Início',zorder=4)
        ax.scatter([target[0]],[target[1]],marker='x',color='#111111',s=75,lw=2,label='Alvo XY',zorder=5)
        ax.add_patch(Circle(target,d['cfg']['rho_tolerance_m'],fill=False,edgecolor='#555555',lw=1))
        ax.scatter([b[-1,0]],[b[-1,1]],facecolors='none',edgecolors=COL['truth'],s=55,lw=1.7,zorder=5)
        bounds=np.vstack((a,b,target,[0,0])); mid=(bounds.max(axis=0)+bounds.min(axis=0))/2
        half=max(float(np.ptp(bounds,axis=0).max())/2+.15,.35)
        ax.set(xlim=(mid[0]-half,mid[0]+half),ylim=(mid[1]-half,mid[1]+half),xlabel='x no referencial odom (m)',ylabel='y no referencial odom (m)')
        ax.set_aspect('equal',adjustable='box'); style(ax)
        ax.set_title(f'{LABELS[name]} • alvo ({target[0]:g}; {target[1]:g}) m')
        if k==0:ax.legend(loc='best')
        ax=axes[1,k]
        et=np.array([p['t_sim'] for p in d['enc']]); tt=np.array([p['t_sim'] for p in d['truth']])
        er=np.linalg.norm(a-target,axis=1); tr=np.linalg.norm(b-target,axis=1)
        ax.plot(et,er,color=COL['odom'],label='Erro em odom',lw=1.8)
        ax.plot(tt,tr,color=COL['truth'],ls='--',label='Erro observado',lw=1.5)
        ax.axhline(d['cfg']['rho_tolerance_m'],color='#666666',ls=':',label='Tolerância odom: 3,5 cm')
        ax.axvline(d['summary']['terminal_clock'],color='#777777',ls='-.',lw=1,label='Chegada confirmada')
        ax.set(xlabel='Tempo simulado absoluto (s)',ylabel='Distância ao alvo (m)',ylim=(-.025,max(er.max(),tr.max())*1.1));style(ax)
        ax.text(.97,.95,f'Erro final em odom: {er[-1]*100:.2f} cm\nErro final observado: {tr[-1]*100:.2f} cm',transform=ax.transAxes,ha='right',va='top',fontsize=10,bbox={'facecolor':'white','edgecolor':'#DDDDDD','alpha':.95})
        if k==0:ax.legend(loc='center right')
    fig.supxlabel('Webots R2025a / ROS 2 Jazzy · posição observada alinhada à origem inicial; usada somente para avaliação',fontsize=10)
    save(fig,'trajetorias_e_erros_pid',files)

    d=data['diagonal']; active=[p for p in d['steps'] if p.get('linear') is not None]
    t=np.array([p['t_sim'] for p in active])
    fig,axes=plt.subplots(2,2,figsize=(14,8.5),layout='constrained')
    fig.suptitle('Como P, I e D participaram do controle • destino na diagonal',fontsize=17,weight='bold')
    for k,(channel,unit,title,cmd) in enumerate([('linear','m/s','Distância → velocidade linear','v'),('angular','rad/s','Rumo → velocidade angular','w')]):
        for row,terms in enumerate([['p','i','d'],['i','d']]):
            ax=axes[row,k]
            for term in terms:ax.plot(t,[p[channel][term] for p in active],color=COL[term],label=term.upper(),lw=1.7)
            if row==0:
                ax.plot(t,[p[cmd] for p in active],color=COL['cmd'],ls='--',lw=1.6,label='Comando limitado')
                limit=d['cfg']['pid_'+channel]['output_max'];ax.axhline(limit,color='#999999',ls=':',lw=1)
                if channel=='angular':ax.axhline(-limit,color='#999999',ls=':',lw=1)
            ax.axhline(0,color='#999999',lw=.7)
            ax.set(xlabel='Tempo simulado absoluto (s)',ylabel=f'Contribuição ({unit})',title=title+(' • escala completa' if row==0 else ' • detalhe de I e D'))
            ax.legend(loc='best');style(ax)
    fig.supxlabel('Saída = P + I + D, limitada; avanço bloqueado durante alinhamento. Painéis inferiores ampliam apenas a escala vertical.',fontsize=10)
    save(fig,'componentes_pid',files)

    fig,axes=plt.subplots(2,2,figsize=(14,8.5),layout='constrained')
    fig.suptitle('Parada observada nos dois ensaios de interrupção',fontsize=18,weight='bold')
    for k,name in enumerate(['odom_loss','short_timeout']):
        d=data[name]; commands=[p for p in d['commands'] if p['clock_sim_s'] is not None]
        ct=[p['clock_sim_s'] for p in commands]; tt=[p['t_sim'] for p in d['truth']]
        for row,(cmd,obs,unit,label) in enumerate([('v','actual_v','m/s','Velocidade linear longitudinal'),('w','actual_w','rad/s','Velocidade angular')]):
            ax=axes[row,k]
            ax.step(ct,[p[cmd] for p in commands],where='post',color=COL['cmd'],ls='--',label='Comando publicado',lw=1.4)
            ax.plot(tt,[p[obs] for p in d['truth']],color=COL['truth'],lw=1.4,label='Movimento observado')
            ax.axvline(d['summary']['terminal_clock'],color='#0072B2',ls='-.',label='Decisão de parada',lw=1.1)
            losses=[p for p in d['events'] if p['event']=='injected_odom_loss']
            if losses:ax.axvline(losses[0]['clock_sim_s'],color='#009E73',ls=':',label='Início do descarte de odom',lw=1.1)
            ax.axhline(0,color='#999999',lw=.7);style(ax)
            ax.set(title=LABELS[name]+' • '+d['summary']['terminal'],xlabel='Tempo simulado absoluto (s)',ylabel=f'{label} ({unit})')
            if row==0:ax.legend(loc='best')
    fig.supxlabel('Perda injetada no consumidor; o publisher continua ativo. Curvas de movimento vêm do simulador, separadas dos comandos.',fontsize=10)
    save(fig,'paradas_pid',files)
    SOURCES[Path(__file__).name]=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    (ROOT/'plot_manifest.json').write_text(json.dumps({'description':'Figures from selected preserved raw records; no resimulation, no interpolation in trajectories.','sources_sha256':SOURCES,'outputs':files},ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({'figures':files},indent=2))

if __name__=='__main__':main()
