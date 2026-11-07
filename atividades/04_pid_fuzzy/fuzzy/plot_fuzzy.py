"""Figures from recorded Fuzzy/PID data and declared membership functions."""
from pathlib import Path
import hashlib,json,math,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'resultados'
SOURCES={}
COL={'PID':'#0072B2','Fuzzy':'#D55E00','actual':'#D55E00','cmd':'#222222'}
LABEL={'straight':'À frente','diagonal':'Na diagonal','behind':'Atrás do robô','odom_loss':'Perda de odometria','short_timeout':'Prazo excedido','nan_input':'Entrada NaN'}

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p,lines=False):
    SOURCES[p.relative_to(ROOT).as_posix()]=sha(p)
    txt=p.read_text(encoding='utf-8')
    return [json.loads(line) for line in txt.splitlines() if line.strip()] if lines else json.loads(txt)
def load_case(folder,kind):
    cfg=read(folder/'scenario.json');origin=read(folder/'odom_origin.json')
    truth=read(folder/'truth_native.jsonl',True);enc=read(folder/'encoders_native.jsonl',True)
    steps=read(folder/('pid_steps.jsonl' if kind=='PID' else 'fuzzy_steps.jsonl'),True)
    commands=read(folder/'commands.jsonl',True);events=read(folder/'events.jsonl',True)
    summary=read(folder/'controller_summary.json')
    x0,y0=origin['truth_world_position'][:2];a=origin['truth_world_yaw'];c,s=math.cos(a),math.sin(a)
    xy=np.array([[c*(p['x']-x0)+s*(p['y']-y0),-s*(p['x']-x0)+c*(p['y']-y0)] for p in truth])
    tt=np.array([p['t_sim'] for p in truth]);target=np.array(cfg['target_odom_xy'])
    return dict(cfg=cfg,truth=truth,enc=enc,steps=steps,commands=commands,events=events,summary=summary,xy=xy,t=tt,rho=np.linalg.norm(xy-target,axis=1),t0=steps[0]['t_sim'])
def style(ax):
    ax.grid(True,color='#D7DCE2',lw=.55,alpha=.8);ax.set_axisbelow(True);ax.spines[['top','right']].set_visible(False)
def save(fig,name,files):
    for ext in ('png','svg'):
        p=OUT/f'{name}.{ext}';fig.savefig(p,dpi=180,facecolor='white',bbox_inches='tight')
        files.append({'path':p.relative_to(ROOT).as_posix(),'sha256':sha(p)})
    plt.close(fig)
def pt(n,d=2):return f'{n:.{d}f}'.replace('.',',')

def main():
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.titlesize':12,'axes.labelsize':10,'legend.fontsize':9,'svg.fonttype':'none'})
    selected=read(OUT/'selected_runs.json');baseline=read(ROOT/'baseline_pid/resultados/selected_runs.json')
    fuzzy={n:load_case(ROOT/p,'Fuzzy') for n,p in selected.items()}
    pid={n:load_case(ROOT/'baseline_pid'/p,'PID') for n,p in baseline.items()}
    files=[]
    fig,axes=plt.subplots(2,3,figsize=(15,9.3),layout='constrained')
    fig.suptitle('TurtleBot3 • Fuzzy e PID nos mesmos três destinos',fontsize=18,weight='bold')
    for k,name in enumerate(['straight','diagonal','behind']):
        ax=axes[0,k];target=np.array(fuzzy[name]['cfg']['target_odom_xy']);bounds=[]
        for label,d in [('PID',pid[name]),('Fuzzy',fuzzy[name])]:
            xy=d['xy'];bounds.extend(xy.tolist());ax.plot(xy[:,0],xy[:,1],color=COL[label],lw=1.8,ls='-' if label=='PID' else '--',label=label)
            ax.scatter([xy[-1,0]],[xy[-1,1]],facecolors='none',edgecolors=COL[label],s=55,lw=1.6,zorder=4)
        ax.scatter([0],[0],color='#555555',s=28,label='Início',zorder=4)
        ax.scatter([target[0]],[target[1]],color='#111111',marker='x',s=70,lw=1.8,label='Alvo',zorder=5)
        ax.add_patch(Circle(target,.035,fill=False,color='#777777',lw=1))
        b=np.vstack((bounds,target,[0,0]));mid=(b.max(axis=0)+b.min(axis=0))/2;half=max(float(np.ptp(b,axis=0).max())/2+.15,.35)
        ax.set(xlim=(mid[0]-half,mid[0]+half),ylim=(mid[1]-half,mid[1]+half),xlabel='x alinhado à origem de odom (m)',ylabel='y alinhado à origem de odom (m)',title=f'{LABEL[name]} • alvo ({pt(target[0],1)}; {pt(target[1],1)}) m')
        ax.set_aspect('equal',adjustable='box');style(ax)
        if k==0:ax.legend(loc='best')
        ax=axes[1,k];text=[]
        for label,d in [('PID',pid[name]),('Fuzzy',fuzzy[name])]:
            elapsed=d['t']-d['t0'];mask=elapsed>=-1e-9
            ax.plot(elapsed[mask],d['rho'][mask],color=COL[label],lw=1.8,ls='-' if label=='PID' else '--',label=label)
            tc=d['summary']['terminal_clock']-d['t0'];ax.axvline(tc,color=COL[label],lw=.9,ls=':',alpha=.65)
            text.append(f'{label}: {pt(tc)} s · erro final {pt(100*d["rho"][-1])} cm')
        ax.axhline(.035,color='#777777',lw=1,ls='-.',label='3,5 cm (critério em odom)')
        ax.set(xlabel='Tempo desde o primeiro cálculo (s)',ylabel='Distância observada ao alvo (m)',ylim=(-.025,max(pid[name]['rho'].max(),fuzzy[name]['rho'].max())*1.1));style(ax)
        ax.text(.97,.96,'\n'.join(text),transform=ax.transAxes,ha='right',va='top',fontsize=9,bbox={'facecolor':'white','edgecolor':'#DDDDDD','alpha':.96})
        if k==0:ax.legend(loc='center right')
    fig.supxlabel('Posição observada no simulador, sem realimentar os controladores. Tempos incluem confirmação de 0,5 s. Uma execução por configuração e alvo.',fontsize=10)
    save(fig,'comparacao_pid_fuzzy',files)

    fig,axes=plt.subplots(2,2,figsize=(14,8.5),layout='constrained')
    fig.suptitle('Correções de rumo • PID e Fuzzy',fontsize=18,weight='bold')
    for k,name in enumerate(['diagonal','behind']):
        for label,d in [('PID',pid[name]),('Fuzzy',fuzzy[name])]:
            st=d['steps'];t=[p['t_sim']-d['t0'] for p in st]
            axes[0,k].plot(t,[p['alpha'] for p in st],color=COL[label],lw=1.3,ls='-' if label=='PID' else '--',label=label)
            axes[1,k].plot(t,[p['w'] for p in st],color=COL[label],lw=1.3,ls='-' if label=='PID' else '--',label=label)
        for row in (0,1):
            ax=axes[row,k];ax.axhline(0,color='#777777',lw=.8);style(ax);ax.legend(loc='best')
            ax.set(xlabel='Tempo desde o primeiro cálculo (s)',ylabel='Erro de rumo α (rad)' if row==0 else 'Comando angular ω (rad/s)',title=LABEL[name])
    fig.supxlabel('Erro calculado da odometria, normalizado em [−π;π]. Curvas incluem a confirmação de chegada; não são trajetórias adicionais.',fontsize=10)
    save(fig,'comparacao_correcao_rumo',files)

    protocol=read(OUT/'predeclared_protocol.json')
    engine=ROOT/'scripts/fuzzy_engine.py';SOURCES[engine.relative_to(ROOT).as_posix()]=sha(engine)
    sys.path.insert(0,str(ROOT/'scripts'));from fuzzy_engine import FuzzySystem,membership
    fig,axes=plt.subplots(2,2,figsize=(14,8.7),layout='constrained')
    fig.suptitle('Regras Fuzzy declaradas antes dos ensaios',fontsize=18,weight='bold')
    mfcolors=['#0072B2','#009E73','#E69F00','#CC79A7','#D55E00']
    names={'very_near':'Muito perto','near':'Perto','far':'Longe','negative_big':'Negativo grande','negative':'Negativo','zero':'Zero','positive':'Positivo','positive_big':'Positivo grande'}
    for k,(channel,xlimit,xlabel,ylabel) in enumerate([('linear',(0,1.7),'Distância ao alvo ρ (m)','Velocidade linear (m/s)'),('angular',(-math.pi,math.pi),'Erro de rumo α (rad)','Velocidade angular (rad/s)')]):
        cfg=protocol['base']['fuzzy_'+channel];x=np.linspace(*xlimit,501);ax=axes[0,k]
        for j,(name,spec) in enumerate(cfg['input_memberships'].items()):ax.plot(x,[membership(float(v),spec) for v in x],color=mfcolors[j],lw=1.7,label=names[name])
        ax.set(xlabel=xlabel,ylabel='Grau de pertinência',ylim=(-.03,1.08),title='Entrada: '+('distância' if channel=='linear' else 'rumo'));style(ax);ax.legend(loc='best')
        system=FuzzySystem(cfg);response=[system.update(float(v),.02,True)['defuzzified_output'] for v in x]
        ax=axes[1,k];ax.plot(x,response,color=COL['Fuzzy'],lw=2,label='Saída defuzzificada')
        for limit in cfg['output_universe']:ax.axhline(limit,color='#777777',ls=':',lw=1)
        ax.set(xlabel=xlabel,ylabel=ylabel,title='Resposta estática antes do gate e da parada');style(ax)
        if channel=='linear':
            ax.set_ylim(-.005,.16);ax.axvspan(0,.035,color='#CCCCCC',alpha=.35,label='Faixa de parada')
        ax.legend(loc='best')
    fig.supxlabel('Mamdani: implicação min, agregação max e centroide por quadratura. O controle externo impõe v=0 no giro e comando zero na chegada.',fontsize=10)
    save(fig,'funcoes_e_respostas_fuzzy',files)

    fig,axes=plt.subplots(2,3,figsize=(15,8.7),layout='constrained')
    fig.suptitle('Fuzzy • parada nos ensaios de interrupção',fontsize=18,weight='bold')
    for k,name in enumerate(['odom_loss','short_timeout','nan_input']):
        d=fuzzy[name];commands=[p for p in d['commands'] if p['clock_sim_s'] is not None];ct=[p['clock_sim_s'] for p in commands]
        ax=axes[0,k];ax.step(ct,[p['v'] for p in commands],where='post',color=COL['cmd'],ls='--',label='Comando linear')
        speeds=[math.hypot(p['velocity_world'][0],p['velocity_world'][1]) for p in d['truth']]
        ax.plot(d['t'],speeds,color=COL['actual'],lw=1.5,label='Velocidade XY observada')
        ax.axvline(d['summary']['terminal_clock'],color='#0072B2',ls='-.',lw=1,label='Último clock no terminal')
        inj=[p for p in d['events'] if p['event'] in ('injected_odom_loss','injected_nan')]
        if inj:ax.axvline(inj[0]['clock_sim_s'],color='#009E73',ls=':',lw=1,label='Injeção')
        ax.axhline(.005,color='#777777',ls=':',lw=.7);ax.set(xlabel='Tempo simulado absoluto (s)',ylabel='Velocidade (m/s)',ylim=(-.005,.15),title=LABEL[name]+' • '+d['summary']['terminal']);style(ax)
        if k==0:ax.legend(loc='best')
        ax=axes[1,k];ax.plot(d['t'],d['rho'],color=COL['actual'],lw=1.5)
        ax.axvline(d['summary']['terminal_clock'],color='#0072B2',ls='-.',lw=1);ax.axhline(.035,color='#777777',ls=':',lw=.7)
        ax.set(xlabel='Tempo simulado absoluto (s)',ylabel='Distância observada ao alvo (m)',ylim=(0,d['rho'].max()*1.1),title='Interrompido antes de chegar');style(ax)
    fig.supxlabel('Dados nativos e clock recebido têm tempos de entrega distintos. NaN foi injetado na cópia local da entrada; ensaio adicional sem comparação PID.',fontsize=10)
    save(fig,'paradas_fuzzy',files)
    SOURCES[Path(__file__).name]=sha(Path(__file__))
    (ROOT/'plot_manifest.json').write_text(json.dumps({'method':'Plots from complete raw records; comparison time origin is first controller calculation. Membership curves from predeclared engine/configuration.','sources_sha256':SOURCES,'outputs':files},ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({'plots':files},indent=2))

if __name__=='__main__':main()
