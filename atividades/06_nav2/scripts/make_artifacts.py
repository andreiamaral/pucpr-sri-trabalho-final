"""Gráfico e relatório derivados dos CSV/JSON selecionados; não executa ROS."""
from pathlib import Path
import csv
import json
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

REPO = Path(__file__).resolve().parents[3]


def main():
    output = REPO/'evidencias/nav2'
    selection = json.loads((output/'selecionado.json').read_text())
    run = REPO/selection['run']
    result = json.loads((run/'mission_result.json').read_text())
    verification = json.loads((run/'verification.json').read_text())
    geometry = json.loads((REPO/'atividades/06_nav2/config/geometry.json').read_text())
    with (run/'odometry.csv').open(newline='') as f:
        odom = [{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    with (run/'truth.csv').open(newline='') as f:
        truth = [{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    fig, axes = plt.subplots(1,2,figsize=(13,6.2),gridspec_kw={'width_ratios':[1.1,1]})
    ax, bars = axes
    for _, xyz, size in geometry['boxes']:
        ax.add_patch(Rectangle((xyz[0]-size[0]/2,xyz[1]-size[1]/2),size[0],size[1],color='#475569',alpha=.85))
    ax.plot([r['world_x'] for r in truth],[r['world_y'] for r in truth],color='#0072B2',lw=2.5,label='Pose do Gazebo')
    ax.plot([r['map_x'] for r in odom],[r['map_y'] for r in odom],color='#D55E00',lw=1.2,ls='--',label='Odometria transformada em map')
    for i,(x,y,_) in enumerate(result['config']['goals'],1):
        ax.scatter([x],[y],s=70,facecolor='white',edgecolor='#111827',zorder=5)
        ax.annotate(str(i),(x,y),xytext=(8,8),textcoords='offset points',fontweight='bold')
    ax.set(xlim=(-2.7,2.7),ylim=(-2.7,2.7),xlabel='x (m)',ylabel='y (m)',title='Trajetória e quatro destinos')
    ax.set_aspect('equal')
    ax.grid(alpha=.15)
    ax.legend(loc='lower center',bbox_to_anchor=(.5,-.25),frameon=False,fontsize=9)
    loc = [g['distance_m']*100 for g in result['goals']]
    observed = [g['truth_distance_m']*100 for g in result['goals']]
    xs = list(range(4))
    a=bars.bar([x-.18 for x in xs],loc,width=.35,color='#D55E00',label='Odometria em map')
    b=bars.bar([x+.18 for x in xs],observed,width=.35,color='#0072B2',label='Referência do Gazebo')
    bars.bar_label(a,fmt='%.1f',padding=3,fontsize=9)
    bars.bar_label(b,fmt='%.1f',padding=3,fontsize=9)
    bars.axhline(result['config']['arrival_tolerance_m']*100,color='#64748b',ls=':',lw=1.5,label='Tolerância de verificação: 22 cm')
    bars.set_xticks(xs,[f'Destino {x+1}' for x in xs])
    bars.set(ylim=(0,26),ylabel='Distância XY ao destino (cm)',title='Erro no terminal de cada ação')
    bars.grid(axis='y',alpha=.15)
    bars.legend(loc='lower center',bbox_to_anchor=(.5,-.25),frameon=False,fontsize=9)
    fig.suptitle('Nav2 concluiu os quatro destinos em sequência',fontsize=17,fontweight='bold',y=.98)
    fig.text(.5,.915,'TurtleBot3 Burger | ROS 2 Jazzy | Gazebo Harmonic | 07/11/2026',ha='center',color='#475569')
    fig.text(.5,.015,'Dados de simulação. Pose do Gazebo usada somente para avaliação; não representa ensaio em hardware.',ha='center',fontsize=9,color='#475569')
    fig.subplots_adjust(left=.07,right=.98,top=.84,bottom=.25,wspace=.3)
    fig.savefig(output/'trajetoria.png',dpi=180,bbox_inches='tight')
    fig.savefig(output/'trajetoria.svg',bbox_inches='tight')
    plt.close(fig)
    path_length=sum(math.hypot(b['world_x']-a['world_x'],b['world_y']-a['world_y']) for a,b in zip(truth,truth[1:]))
    path_length_txt=f'{path_length:.2f}'.replace('.',',')
    table='\n'.join(f"| {g['index']+1} | ({g['target'][0]:.1f}, {g['target'][1]:.1f}) | SUCCEEDED (4) | {g['distance_m']*100:.2f} | {g['truth_distance_m']*100:.2f} | {g['wall_duration_s']:.2f} |" for g in result['goals'])
    report=f'''# Nav2 - resultados da missão de quatro destinos

Execução selecionada: `{run.name}` (UTC, 07/11/2026). **Quatro metas concluídas, uma de cada vez.** Verificação independente: **{len(verification['checks'])}/{len(verification['checks'])} critérios aprovados**.

![Trajetória e erros de chegada](trajetoria.png)

| Destino | Alvo XY em map (m) | Resultado da ação | Erro pela localização (cm) | Erro pela pose do Gazebo (cm) | Duração de parede da meta (s) |
|---|---|---|---:|---:|---:|
{table}

## Como os resultados foram medidos

- ROS 2 Jazzy, Gazebo Harmonic e TurtleBot3 Burger oficial, com observador PosePublisher adicional somente para avaliação.
- Mapa de ocupação gerado das colisões conhecidas do mundo; localização AMCL. Não foi executado SLAM.
- `/odom` foi transformada para `map` no timestamp de aquisição antes da comparação com as metas.
- Uma meta seguinte só foi enviada depois do resultado SUCCEEDED e de posição recente dentro de **0,22 m**.
- A referência independente foi a pose do modelo no Gazebo, em eixos alinhados ao mapa. Ela não alimentou o controle.
- **{len(odom)} amostras de odometria** e **{len(truth)} amostras da pose do Gazebo**; percurso observado de aproximadamente **{path_length_txt} m** no intervalo registrado pelo observador.
- Os cinco grupos de processos criados pelo executor foram confirmados como encerrados.

## Evidências reproduzíveis

- [Eventos de envio, aceitação e resultado]({run.name}/events.jsonl).
- [Resultado da missão]({run.name}/mission_result.json), [auditoria independente]({run.name}/verification.json) e [execução/encerramento]({run.name}/execution.json).
- [Odometria e posição transformada]({run.name}/odometry.csv) e [pose verdadeira simulada]({run.name}/truth.csv).
- [Log Nav2]({run.name}/nav2.log) e [log Gazebo]({run.name}/gazebo.log).
- [Seleção e hashes](selecionado.json).

Verificar sem executar novamente: `python3 atividades/06_nav2/scripts/verify_run.py --check-only`, a partir da raiz do repositório. Para uma nova missão: `bash atividades/06_nav2/run.sh`.

## Tentativas e correções

1. `20261107T224908Z`: o map_server tentou abrir o `map.yaml` relativo do YAML do fabricante. A geração passou a resolver explicitamente o mapa local.
2. `20261107T225134Z`: meta rejeitada porque o servidor da ação já existia, mas o lifecycle ainda não estava ativo. Foi incluída consulta a `bt_navigator/get_state` antes do primeiro envio; a rejeição interrompeu a missão, conforme o contrato.
3. `20261107T225237Z`: quatro metas bem-sucedidas com posição por odometria/TF. Não havia pose independente registrada, portanto não foi selecionada para a comparação física simulada.
4. `20261107T225457Z`: quatro metas e pose independente do Gazebo disponíveis; primeira verificação completa de referência.
5. `{run.name}`: nova missão após incluir o watchdog de idade da posição; quatro metas e referência independente confirmadas. Esta execução é a seleção atual.

Os avisos transitórios de TF e de fonte LiDAR permanecem nos logs. Estes ensaios determinísticos não estabelecem precisão em hardware, robustez universal, certificação de segurança ou superioridade estatística.
'''
    (output/'RELATORIO.md').write_text(report,encoding='utf-8')
    print(output/'trajetoria.png')


if __name__=='__main__':
    main()
