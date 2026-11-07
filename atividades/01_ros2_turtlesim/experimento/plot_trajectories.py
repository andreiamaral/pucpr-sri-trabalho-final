"""Gráfico dos CSV observados; não executa ROS nem altera as evidências."""
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent
RUN = ROOT / 'results/20261018T172638Z'
result = json.loads((RUN / 'result.json').read_text())
plt.rcParams.update({'font.size': 10, 'axes.titlesize': 13, 'axes.titleweight': 'bold'})
fig, axes = plt.subplots(1, 2, figsize=(11, 5.7), sharex=True, sharey=True)
for ax, case, title in zip(axes, ['quadrado', 'posicao'], ['Atividade 1 — quadrado', 'Atividade 2 — alvo (2, 8)']):
    with (RUN / case / 'trajectory.csv').open() as handle:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(handle)]
    controller = json.loads((RUN / case / 'controller.json').read_text())
    initial = controller['initial_pose']
    targets = [(initial['x'], initial['y'])] + controller['targets']
    ax.plot([p[0] for p in targets], [p[1] for p in targets], '--', color='#9b9b9b', lw=1.7, label='Percurso de referência')
    ax.plot([r['x'] for r in rows], [r['y'] for r in rows], color='#0072B2', lw=2.2, label='Pose observada')
    ax.scatter([initial['x']], [initial['y']], marker='o', s=65, color='#009E73', zorder=4, label='Início')
    ax.scatter([p[0] for p in controller['targets']], [p[1] for p in controller['targets']],
               marker='x', s=65, color='#D55E00', linewidths=2, zorder=5, label='Alvos')
    summary = next(r for r in result['results'] if r['name'] == case)
    ax.set_title(title)
    ax.set_xlabel('x — unidades internas do turtlesim')
    ax.set_xlim(1, 9)
    ax.set_ylim(1, 9)
    ax.set_aspect('equal')
    ax.grid(alpha=0.2)
    ax.text(0.03, 0.04, f"Erro final: {summary['final_error']:.5f}\n{summary['trajectory_samples']} amostras de pose",
            transform=ax.transAxes, bbox={'facecolor': 'white', 'edgecolor': '#dddddd', 'alpha': 0.95})
    ax.spines[['top', 'right']].set_visible(False)
axes[0].set_ylabel('y — unidades internas do turtlesim')
handles, labels = axes[0].get_legend_handles_labels()
fig.legend(handles, labels, loc='lower center', ncol=4, frameon=False, bbox_to_anchor=(0.5, 0.01))
fig.suptitle('Os dois percursos terminaram dentro da tolerância definida de 0,05', fontsize=15, y=0.97)
fig.text(0.5, 0.07, 'Fonte: observador independente de /turtle1/pose · ROS 2 Jazzy · 18/10/2026\n'
         'Simulação: não representa distância física medida nem ensaio com robô real.', ha='center', fontsize=9)
fig.subplots_adjust(left=0.07, right=0.98, top=0.86, bottom=0.20, wspace=0.16)
fig.savefig(RUN / 'trajetos.png', dpi=180, bbox_inches='tight')
fig.savefig(RUN / 'trajetos.svg', bbox_inches='tight')
plt.close(fig)
print(RUN / 'trajetos.png')
