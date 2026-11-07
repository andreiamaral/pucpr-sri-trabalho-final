"""Plot captured LiDAR points. The manifest maps actual CSV columns and reference geometry."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def load_table(root, spec):
    path = root/spec['path']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == spec['sha256']
    with path.open(encoding='utf-8', newline='') as f:
        rows = list(csv.DictReader(f))
    return {name: np.array([float(r[column]) for r in rows])
            for name, column in spec['columns'].items()}


def draw_geometry(ax, polygons):
    for i, polygon in enumerate(polygons):
        p = np.array(polygon['xy'])
        p = np.vstack([p, p[0]])
        ax.plot(p[:, 0], p[:, 1], color='#73808B', lw=1.1,
                label='Geometria de referência' if i == 0 else None, zorder=2)


def save(fig, folder, name):
    for ext in ('png', 'svg'):
        fig.savefig(folder/f'{name}.{ext}', dpi=180, bbox_inches='tight')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('manifest', type=Path)
    args = parser.parse_args()
    root = args.manifest.resolve().parent
    manifest = json.loads(args.manifest.read_text(encoding='utf-8'))
    points = load_table(root, manifest['points'])
    path = load_table(root, manifest['trajectory'])
    # Negative control: keep the sensor mounting, but freeze the base at odom origin.
    offset = manifest['local_control_sensor_offset_xyz']
    points['x_local'] = points['x_local']+offset[0]
    points['y_local'] = points['y_local']+offset[1]
    n = len(points['x_odom'])
    assert n > 0 and all(np.isfinite(v).all() for v in points.values())
    times = points['t']-points['t'].min()
    polygons = manifest['geometry_polygons']
    all_x = list(points['x_odom'])+list(points['x_truth'])+list(points['x_local'])
    all_y = list(points['y_odom'])+list(points['y_truth'])+list(points['y_local'])
    for polygon in polygons:
        all_x.extend(p[0] for p in polygon['xy'])
        all_y.extend(p[1] for p in polygon['xy'])
    lims = (min(all_x)-.2, max(all_x)+.2, min(all_y)-.2, max(all_y)+.2)
    plt.rcParams.update({'font.size':11, 'axes.spines.top':False,
                         'axes.spines.right':False, 'axes.grid':True,
                         'grid.alpha':.2, 'axes.facecolor':'#FAFBFD'})
    output = root/'resultados'
    output.mkdir(exist_ok=True)

    fig, ax = plt.subplots(figsize=(10, 8))
    scatter = ax.scatter(points['x_odom'], points['y_odom'], c=times, cmap='viridis',
                         s=1.1, alpha=.55, edgecolors='none', rasterized=True, zorder=3)
    draw_geometry(ax, polygons)
    ax.plot(path['x_truth'], path['y_truth'], color='#C64D32', lw=1.8,
            ls='--', label='Trajetória de referência', zorder=4)
    ax.plot(path['x_odom'], path['y_odom'], color='#202A35', lw=1.8,
            label='Trajetória por odometria', zorder=5)
    ax.scatter(path['x_odom'][0], path['y_odom'][0], marker='o', s=65,
               facecolors='white', edgecolors='#202A35', zorder=6, label='Início')
    ax.scatter(path['x_odom'][-1], path['y_odom'][-1], marker='s', s=60,
               color='#202A35', zorder=6, label='Fim')
    ax.set(xlabel='X em odom (m)', ylabel='Y em odom (m)')
    ax.set_aspect('equal', adjustable='box')
    geometry_x = [v[0] for p in polygons for v in p['xy']]
    geometry_y = [v[1] for p in polygons for v in p['xy']]
    ax.set_xlim(min(min(points['x_odom']), min(geometry_x))-.2,
                max(max(points['x_odom']), max(geometry_x))+.2)
    ax.set_ylim(min(min(points['y_odom']), min(geometry_y))-.2,
                max(max(points['y_odom']), max(geometry_y))+.2)
    ax.legend(loc='upper left', bbox_to_anchor=(.09,.90), framealpha=.95, fontsize=9)
    fig.colorbar(scatter, ax=ax, shrink=.8, pad=.025,
                 label='Tempo desde a primeira varredura aceita (s)')
    fig.suptitle('LiDAR: mapa acumulado no referencial odom',
                  fontsize=18, fontweight='bold', y=.98)
    ax.set_title(manifest['subtitle'], fontsize=11, pad=12)
    fig.text(.5,.025,
             f'{n:,}'.replace(',','.')+' retornos válidos acumulados · pontos de superfície, sem inferir espaço livre\n'
             'Odometria das rodas; posição real do simulador usada apenas na avaliação',
             ha='center', fontsize=10, color='#4B5563')
    fig.tight_layout(rect=(0,.07,1,.95))
    save(fig, output, 'mapa_acumulado_odom')

    fig, axes = plt.subplots(1,3,figsize=(15,6))
    variants = [('local','Scans fixados na pose inicial', 'Movimento ignorado; montagem mantida'),
                ('odom','Transformado para odom', 'Mapa produzido pela prática'),
                ('truth','Transformado pela pose real', 'Referência para avaliar a deriva')]
    for ax, (key,title,subtitle) in zip(axes,variants):
        scatter = ax.scatter(points['x_'+key], points['y_'+key], c=times,
                             cmap='viridis', s=.75, alpha=.5,
                             edgecolors='none', rasterized=True)
        draw_geometry(ax, polygons)
        if key != 'local':
            ax.plot(path['x_'+key], path['y_'+key], color='#202A35', lw=1)
        ax.set(xlim=lims[:2], ylim=lims[2:],
               xlabel='X (m)', ylabel='Y (m)', title=title+'\n'+subtitle)
        ax.set_aspect('equal', adjustable='box')
    fig.suptitle('A transformação posiciona cada varredura no espaço percorrido',
                 fontsize=17, fontweight='bold', y=.98)
    fig.text(.5,.045,'Mesmos retornos, mesma escala e mesmas cores de tempo nos três painéis\n'
             'A posição real é usada somente como referência de avaliação; não corrige o mapa em odom.',
             ha='center', fontsize=10, color='#4B5563')
    fig.subplots_adjust(left=.05,right=.98,bottom=.16,top=.82,wspace=.25)
    save(fig, output, 'comparacao_referenciais')
    print(json.dumps({'points_plotted':n, 'figures':2,
                      'files':['mapa_acumulado_odom.png','mapa_acumulado_odom.svg',
                               'comparacao_referenciais.png','comparacao_referenciais.svg']}))


if __name__=='__main__':
    main()
