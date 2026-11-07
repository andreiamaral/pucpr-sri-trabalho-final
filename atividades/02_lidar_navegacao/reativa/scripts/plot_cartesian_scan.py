"""Converte um LaserScan nativo do TurtleBot3 preservado na navegação reativa."""
from pathlib import Path
import csv
import hashlib
import json
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]


def main():
    selected=json.loads((ROOT/'resultados/selected_runs.json').read_text())
    source=ROOT/selected['front_exit_left']/'scans.jsonl'
    points=[]
    for line_index,line in enumerate(source.read_text().splitlines(),1):
        scan=json.loads(line)
        for i,value in enumerate(scan['ranges']):
            try:
                distance=float(value)
            except (ValueError,TypeError):
                continue
            if not math.isfinite(distance) or not scan['range_min']<=distance<=scan['range_max']:
                continue
            angle=scan['angle_min']+i*scan['angle_increment']
            points.append([i,angle,distance,distance*math.cos(angle),distance*math.sin(angle)])
        if points:
            break
    if not points:
        raise RuntimeError('Nenhum retorno válido nas varreduras do cenário selecionado.')
    error=max(abs(math.hypot(p[3],p[4])-p[2]) for p in points)
    out=ROOT/'resultados'
    with (out/'turtlebot3_cartesiano.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['beam','angle_rad','range_m','x_m','y_m'])
        writer.writerows(points)
    summary={'source':source.relative_to(ROOT).as_posix(),'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
             'selected_line_1_based':line_index,'selection_rule':'First scan with valid returns in front_exit_left scenario',
             'header':scan['header'],'ranges':len(scan['ranges']),'valid_points':len(points),
             'excluded_ranges':len(scan['ranges'])-len(points),'angle_increment_rad':scan['angle_increment'],
             'max_inverse_range_error_m':error,'inverse_range_check_passed':error<1e-10,
             'processed_client_date':'2026-11-07','scope':'Historical native TurtleBot3/Webots LaserScan reprocessed; no new simulation.'}
    (out/'turtlebot3_cartesiano.json').write_text(json.dumps(summary,indent=2)+'\n')
    fig,ax=plt.subplots(figsize=(6.5,6.5))
    ax.scatter([p[3] for p in points],[p[4] for p in points],s=12,color='#0072B2',label='Retornos válidos')
    ax.scatter([0],[0],marker='^',s=90,color='#D55E00',label='Origem do LiDAR')
    ax.set(xlabel='x no referencial do sensor (m)',ylabel='y no referencial do sensor (m)',
           title=f'LiDAR nativo do TurtleBot3: {len(points)} pontos cartesianos')
    ax.set_aspect('equal')
    ax.grid(alpha=.2)
    ax.legend(loc='lower right')
    fig.text(.5,.015,'Webots / ROS 2 · scan de 18/10/2026 reprocessado em 07/11/2026',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.04,1,1))
    fig.savefig(out/'turtlebot3_cartesiano.png',dpi=160)
    plt.close(fig)
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
