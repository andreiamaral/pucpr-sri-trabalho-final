# Árvore TF da base, LiDAR e rodas — 18/10/2026

**A04-1 executada tecnicamente no Gazebo Harmonic 8.15.0 e ROS 2 Jazzy**, em Ubuntu 24.04 via WSL. A prática monta os seis referenciais pedidos em SRI4 p. 27 e SRI4-TF p. 34, verifica as transformações e mostra como acompanham a base em três poses. Usou um modelo didático de quatro rodas compatível com as medidas do enunciado.

![Origens medidas dos frames nas três poses](resultados/frames_poses_testadas.png)

## Montagem exigida e árvore

```mermaid
graph TD
    W[world] -->|pose observada no Gazebo| B[base_link]
    B --> F[base_footprint]
    B --> L[lidar_link]
    B --> FL[wheel_fl_link]
    B --> FR[wheel_fr_link]
    B --> RL[wheel_rl_link]
    B --> RR[wheel_rr_link]
```

| Filho direto de `base_link` | X (m) | Y (m) | Z (m) |
|---|---:|---:|---:|
| `base_footprint` | 0 | 0 | −0,16 |
| `lidar_link` | 0 | 0 | +0,20 |
| `wheel_fl_link` | +0,18 | +0,14 | −0,03 |
| `wheel_fr_link` | +0,18 | −0,14 | −0,03 |
| `wheel_rl_link` | −0,18 | +0,14 | −0,03 |
| `wheel_rr_link` | −0,18 | −0,14 | −0,03 |

Todas as rotações dos seis filhos em relação à base são zero: quaternion ROS `(x,y,z,w)=(0,0,0,1)`. X aponta à frente, Y à esquerda e Z para cima. FL/FR significam dianteira esquerda/direita e RL/RR traseira esquerda/direita.

Fonte preservada: [SRI4 p. 27](fontes/SRI4-pagina-027.png) e [SRI4-TF p. 34](fontes/SRI4-TF-pagina-034.png). [Método, convenções e fontes oficiais](METODO_E_CRITERIOS.md) explicam também a direção `base_link → base_footprint`, mantida conforme o enunciado.

## O que foi medido

A árvore contém **8 frames e 7 arestas**. Foram aprovadas **168 consultas TF2: 56 pares ordenados de frames diferentes × 3 poses**. O erro máximo de translação calculado pelo executor foi `2.001e-16 m`; o erro angular calculado foi zero. Esses valores medem consistência numérica do ensaio, não precisão de um sensor físico. Consultas correlacionadas não são 168 amostras experimentais independentes.

| Pose observada | Base em world [x,y,z] (m) | Yaw (°) | Instante simulado (s) | Consultas |
|---|---|---:|---:|---:|
| A — inicial | [0.0, 0.0, 0.16] | 0 | 1.250 | 56/56 |
| B — deslocada | [1.0, -0.5, 0.16] | 0 | 1.650 | 56/56 |
| C — girada | [1.0, -0.5, 0.16] | 90 | 2.050 | 56/56 |

As seis relações estáticas foram enviadas uma única vez. O assinante tardio recebeu os seis frames em `0.000798 s` de parede, sem republicação. É uma observação local, não um benchmark de latência.

Na execução final foram contadas **41 publicações dinâmicas e 41 mensagens dinâmicas gravadas**, além de 47 lotes de poses observadas, 1 mensagem estática e 1915 mensagens de relógio. O registro de `/clock` é uma amostragem de recepção; não se afirma captura de todos os seus ticks.

## Como interpretar as transformações

`lookup_transform(target, source, t)` fornece a transformação que leva coordenadas de `source` para `target`. A composição é `T_A_C = T_A_B × T_B_C`. Para um ponto: `p_A = R_A_B × p_B + t_A_B`. Na inversa, a translação é `−Rᵀt`; só trocar o sinal é insuficiente quando há rotação.

Exemplo da pose C: a base está em `(1; −0,5; 0,16)` m e girou +90° no mundo. A origem da roda FL, deslocada `(0,18; 0,14; −0,03)` m na base, aparece em `(0,86; −0,32; 0,13)` m no mundo. O LiDAR fica em `(1; −0,5; 0,36)` m e o footprint em `(1; −0,5; 0)` m. A distância vertical entre footprint e LiDAR continua 0,36 m. A rotação muda a direção dos deslocamentos no mundo, mas não a montagem relativa ao robô.

## Evidência temporal e auditoria

`PosePublisher` do Gazebo publicou o modelo e seus links; `ros_gz_bridge` levou as poses a `/tf_pratica/observed_poses`. O publicador criou `world → base_link` a partir da pose **recebida** e preservou seu timestamp. Os comandos de pose e respostas do serviço foram registrados separadamente. A origem do modelo coincide com `base_link`, conferida no SDF e nas poses dos links.

Publicador/consumidor TF usaram `use_sim_time=true`. As 56 consultas de cada pose pediram o mesmo instante exato da observação, sem usar `Time(0)` como substituto. As seis montagens foram publicadas via `StaticTransformBroadcaster`; o assinante tardio testou a durabilidade `TRANSIENT_LOCAL`.

O executor exige erro inferior a `1e−8 m` e `1e−7 rad`. A [auditoria independente](AUDITORIA_INDEPENDENTE.md) recalcula as transformações a partir da base observada, confere matrizes/quaternions, inversas, composições, pontos não nulos e carimbos; seu alvo numérico é `1e−9 m`/matriz. São tolerâncias desta implementação. Foram aprovadas as 50 verificações da auditoria, incluindo 1.008 composições entre três frames. Seu recálculo independente apresentou erro máximo de translação `3.554e-16 m`. [Resultado estruturado da auditoria](AUDITORIA_INDEPENDENTE.json).

## Tentativas e limites

A tentativa inicial `attempts/20261018T201734Z` passou nas consultas, mas gravou 40 das 41 mensagens dinâmicas publicadas: a última callback ainda estava pendente no encerramento. A versão final interrompe novas publicações e processa as callbacks pendentes antes de fechar os arquivos. O ensaio foi repetido; a tentativa inicial e seus snapshots foram preservados para rastreabilidade. O arquivo `resultados/selected_run.json` identifica a execução usada nos resultados atuais.

As poses foram impostas pelo serviço `set_pose` para exercitar translação e rotação. O modelo é uma montagem rígida estática; o ensaio não mede condução, odometria ou dinâmica das rodas. Os frames das rodas representam os pontos de montagem, com rotação relativa zero. Uma rotação interna do cilindro visual só orienta a geometria desenhada.

O deslocamento fixo de `base_footprint` representa o chão nas poses niveladas testadas, com Z da base igual a 0,16 m. Não implementa projeção dinâmica em terreno inclinado. O `lidar_link` é o referencial de montagem: esta atividade não produziu novos scans. O frame `world` usa a pose verdadeira do simulador; não foi chamado de `odom` ou `map`. A prática A04-2 de acumulação de LiDAR em `odom` permanece pendente.

## Código, dados e reprodução

Execução selecionada: `attempts/20261018T202027Z`. O ensaio rodou o servidor do Gazebo sem interface gráfica; a figura foi gerada dos lookups TF2 medidos. Os processos criados para o ensaio foram encerrados; a verificação consta em `resultados/process_cleanup.json`.

- [Guia de execução e ambiente](README_EXECUCAO.md).
- `scripts/build_world.py`: modelo SDF de quatro rodas; `scripts/tf_experiment.py`: TF, captura e consultas; `scripts/run_experiment.py`: inicialização isolada, snapshots e encerramento.
- [Poses observadas e respostas de serviço](resultados/poses_testadas.json), [168 consultas em JSON](resultados/lookups.json) e [CSV](resultados/lookups.csv).
- Registros brutos em `attempts/20261018T202027Z/captures`: poses, `/tf`, `/tf_static`, `/clock` e logs do serviço. Código e SDF efetivamente usados ficam no diretório da tentativa.
- [Verificação de proveniência](resultados/provenance_checks.json), [estatísticas de captura](resultados/capture_statistics.json) e [assinante tardio](resultados/late_static_subscriber.json).
- [Figura SVG](resultados/frames_poses_testadas.svg). `build_plot_manifest.py` seleciona 21 origens medidas e guarda o hash da fonte em `plot_manifest.json`; `plot_tf.py` desenha a figura, sem gerar valores experimentais.

Para reproduzir no ambiente já instalado, no Ubuntu/WSL:

```bash
source /opt/ros/jazzy/setup.bash
cd '/mnt/c/Users/andre/Desktop/MestradoPUC/tf_base_lidar_rodas_2026-10-18'
python3 scripts/run_experiment.py
```

Cada execução cria uma nova pasta de tentativa e atualiza a seleção de resultados. Para emitir um novo relatório, repetir a auditoria e a geração da figura antes de atualizar os registros; não reaproveitar hashes de outra execução.

## Continuidade

Estado técnico do inventário: **5 práticas executadas e 6 pendentes**. Próxima: A04-2, acumular scans transformados em `odom`. Depois: PID, Fuzzy, combinação PID/Fuzzy, detecção de objetos e rota de quatro metas com Nav2. Esta atualização sucede os estados anteriores 4/7, 3/8 e 2/9 preservados como histórico.

Execução técnica documentada para a disciplina isolada de Sistemas Robóticos Inteligentes. Entrega ao professor/AVA e aprovação acadêmica não comprovadas.
