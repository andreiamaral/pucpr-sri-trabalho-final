"""Render a single measured simulated LaserScan; does not generate or alter readings."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('results',type=Path)
    args=parser.parse_args()
    summary=json.loads((args.results/'summary.json').read_text())
    with (args.results/'selected_scan_points.csv').open() as handle:
        rows=list(csv.DictReader(handle))
    xs=[float(r['x_m']) for r in rows]; ys=[float(r['y_m']) for r in rows]
    scan=summary['selected_scan']; meta=summary['selected_scan_metadata']
    valid=scan['counts']['valid']; invalid=scan['beams']-valid
    fig,ax=plt.subplots(figsize=(10,9),dpi=160)
    fig.patch.set_facecolor('#ffffff'); ax.set_facecolor('#f8fafb')
    ax.scatter(xs,ys,s=15,c='#0072B2',label='Retornos válidos do LiDAR',zorder=3)
    ax.scatter([0],[0],s=70,c='#D55E00',marker='o',label='Origem do sensor',zorder=5)
    ax.axhline(0,color='#b0b7bf',lw=.8); ax.axvline(0,color='#b0b7bf',lw=.8)
    extent=max(max(abs(x) for x in xs),max(abs(y) for y in ys),1.0)*1.15
    ax.set_xlim(-extent,extent); ax.set_ylim(-extent,extent)
    ax.set_aspect('equal',adjustable='box')
    ax.grid(color='#dce1e6',linewidth=.7,alpha=.8)
    ax.xaxis.set_major_locator(MultipleLocator(1 if extent<7 else 2))
    ax.yaxis.set_major_locator(MultipleLocator(1 if extent<7 else 2))
    ax.set_xlabel('x no frame do sensor (m)',fontsize=12)
    ax.set_ylabel('y no frame do sensor (m)',fontsize=12)
    ax.spines['top'].set_visible(False); ax.spines['right'].set_visible(False)
    fig.suptitle('LiDAR: distâncias e ângulos convertidos em pontos 2D',fontsize=17,fontweight='bold',y=.98)
    ax.set_title(f'{valid} pontos válidos · {invalid} leituras descartadas · uma varredura',fontsize=12,pad=13)
    ax.legend(loc='upper center',bbox_to_anchor=(.5,-.10),ncol=2,frameon=False,fontsize=11)
    timestamp=scan['stamp']['sec']+scan['stamp']['nanosec']/1e9
    fig.text(.5,.047,f"Simulação Gazebo → ROS 2 LaserScan · frame: {scan['frame_id']}\n"
             f"Tempo do sensor: {timestamp:.3f} s · alcance declarado: {meta['range_min']:.2f}–{meta['range_max']:.2f} m\n"
             'Pontos de retorno no frame local; não é um mapa global nem uma grade de ocupação.',
             ha='center',va='center',fontsize=9.5,color='#4b5563')
    fig.subplots_adjust(top=.89,bottom=.20,left=.11,right=.96)
    for suffix in ('png','svg'):
        fig.savefig(args.results/f'lidar_cartesiano_2d.{suffix}',dpi=180,bbox_inches='tight',facecolor='white')
    plt.close(fig)
    print(json.dumps({'plotted_points':len(rows),'equal_axis':True,'images':['lidar_cartesiano_2d.png','lidar_cartesiano_2d.svg']}))


if __name__=='__main__':
    main()
