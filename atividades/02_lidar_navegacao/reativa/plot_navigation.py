"""Plot actual recorded navigation, from an explicit final-run manifest."""
import argparse
import csv
import json
import math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

COLORS = {'path':'#0072B2','start':'#009E73','end':'#D55E00',
          'obstacle':'#8D969F','observed':'#0072B2','command':'#D55E00'}


def numeric(rows, key):
    values=[]
    for row in rows:
        try:
            values.append(float(row[key]))
        except (ValueError,TypeError):
            values.append(math.nan)
    return values


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('manifest',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    manifest=json.loads(args.manifest.read_text(encoding='utf-8'))
    base=args.manifest.parent
    cases=manifest['cases']
    for case in cases:
        with (base/case['telemetry']).open(encoding='utf-8',newline='') as handle:
            case['rows']=list(csv.DictReader(handle))
        if len(case['rows'])<2:
            raise ValueError('Telemetria insuficiente para gráfico.')
    args.output.mkdir(parents=True,exist_ok=True)
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                         'axes.grid':True,'grid.alpha':.24,'axes.facecolor':'#F7F9FB'})
    nav=[case for case in cases if case.get('navigation',True)]
    fig,axes=plt.subplots(1,len(nav),figsize=(3.8*len(nav),6.4),squeeze=False)
    xs=[]; ys=[]
    for case in nav:
        xs.extend(numeric(case['rows'],'x')); ys.extend(numeric(case['rows'],'y'))
        for obstacle in case['obstacles']:
            x,y=obstacle['center_xy']; sx,sy=obstacle['size_xy']
            xs.extend([x-sx/2,x+sx/2]); ys.extend([y-sy/2,y+sy/2])
    xs=[v for v in xs if math.isfinite(v)]; ys=[v for v in ys if math.isfinite(v)]
    xmin,xmax=min(xs)-.5,max(xs)+.5; ymin,ymax=min(ys)-.5,max(ys)+.5
    for ax,case in zip(axes.flat,nav):
        rows=case['rows']; x=numeric(rows,'x'); y=numeric(rows,'y')
        for i,obstacle in enumerate(case['obstacles']):
            ox,oy=obstacle['center_xy']; sx,sy=obstacle['size_xy']
            ax.add_patch(Rectangle((ox-sx/2,oy-sy/2),sx,sy,facecolor=COLORS['obstacle'],
                                   edgecolor='#58616A',alpha=.7,label='Obstáculo' if i==0 else None))
        ax.plot(x,y,color=COLORS['path'],lw=2,label='Trajetória observada')
        ax.scatter(x[0],y[0],c=COLORS['start'],s=45,zorder=4,label='Início')
        ax.scatter(x[-1],y[-1],c=COLORS['end'],marker='s',s=40,zorder=4,label='Fim')
        radius=case['conservative_radius_m']
        ax.add_patch(Circle((x[-1],y[-1]),radius,fill=False,color=COLORS['end'],lw=1.4))
        ax.set_aspect('equal',adjustable='box')
        ax.set_xlim(xmin,xmax); ax.set_ylim(ymin,ymax)
        ax.set_xlabel('X no mundo simulado (m)'); ax.set_ylabel('Y no mundo simulado (m)')
        ax.set_title(case['label']+'\n'+case['annotation'],fontsize=11,pad=12)
    handles,labels=axes.flat[-1].get_legend_handles_labels()
    # A free-space case may be the last panel; collect missing obstacle legend.
    for ax in axes.flat:
        hh,ll=ax.get_legend_handles_labels()
        for handle,label in zip(hh,ll):
            if label not in labels:
                handles.append(handle); labels.append(label)
    fig.suptitle('TurtleBot3 Burger: navegação guiada pelo LiDAR',fontsize=18,fontweight='bold',y=.98)
    fig.legend(handles,labels,loc='lower center',ncol=4,frameon=False,bbox_to_anchor=(.5,.07))
    fig.text(.5,.018,'Webots / ROS 2 Jazzy · pose observada pelo Supervisor\nCírculo final = envoltória conservadora do robô',ha='center',fontsize=10,color='#4B5563')
    fig.tight_layout(rect=(0,.15,1,.91))
    for ext in ('png','svg'):
        fig.savefig(args.output/f'trajetorias_desvio_lidar.{ext}',dpi=160,bbox_inches='tight')
    plt.close(fig)

    fig,axes=plt.subplots(len(cases),1,figsize=(12,2.2*len(cases)+1.6),squeeze=False)
    velocities=[v for case in cases for key in ('cmd_v','actual_v')
                for v in numeric(case['rows'],key) if math.isfinite(v)]
    vmin=min(-.025,min(velocities)-.015)
    vmax=max(.2,max(velocities)+.015,manifest['nominal_speed_m_s']*1.35)
    for ax,case in zip(axes.flat,cases):
        rows=case['rows']; t=numeric(rows,'t_sim'); t=[v-t[0] for v in t]
        ax.step(t,numeric(rows,'cmd_v'),where='post',lw=1.8,color=COLORS['command'],label='Comando linear')
        ax.plot(t,numeric(rows,'actual_v'),lw=1.2,color=COLORS['observed'],label='Velocidade observada')
        ax.set_title(case['label']+' — '+case.get('timeline_annotation',''),loc='left',fontsize=11)
        ax.set_ylabel('Velocidade (m/s)'); ax.set_xlabel('Tempo simulado desde a primeira amostra (s)')
        ax.axhline(manifest['nominal_speed_m_s'],color='#6B7280',ls=':',lw=1)
        ax.set_ylim(vmin,vmax)
    handles,labels=axes.flat[0].get_legend_handles_labels()
    fig.suptitle('Avanço com comando fixo e paradas registradas',fontsize=17,fontweight='bold',y=.995)
    fig.legend(handles,labels,loc='lower center',ncol=2,frameon=False,bbox_to_anchor=(.5,.025))
    fig.text(.5,.006,'Dados efetivamente registrados; giro e proteção usam velocidade linear zero. O watchdog é medido em tempo de parede.',ha='center',fontsize=9,color='#4B5563')
    fig.tight_layout(rect=(0,.065,1,.97))
    for ext in ('png','svg'):
        fig.savefig(args.output/f'velocidade_e_paradas.{ext}',dpi=160,bbox_inches='tight')
    plt.close(fig)
    print(json.dumps({'cases':len(cases),'navigation_cases':len(nav),'output':str(args.output)}))


if __name__=='__main__':
    main()
