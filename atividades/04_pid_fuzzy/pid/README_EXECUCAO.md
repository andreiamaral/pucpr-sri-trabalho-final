# A05-1 — PID de posição no TurtleBot3 Burger

Em 18/10/2026 foram executados cinco ensaios no **TurtleBot3 Burger oficial do Webots R2025a**: três posições desejadas, perda intencional da entrada de odometria após movimento e um timeout curto. Os três alvos chegaram com erro final de odometria inferior a 3,5 cm e erro físico de aproximadamente 2,7–2,8 cm. Todos os ensaios terminaram com parada física observada. Não houve tentativa malsucedida nem alteração de ganhos após o início dos testes.

O enunciado de SRI5, página 19, pede PID no TurtleBot3 para navegar até uma posição desejada. As páginas 7–11 apresentam P, I, D e sintonia. O arquivo da aula `PID_turtlebot.py` opera no turtlesim, tem P linear e ganho integral angular zero; foi lido como referência conceitual. Esta execução implementa dois PIDs completos no Burger, usando odometria de encoders. Fuzzy, controle híbrido e desvio de obstáculos são exercícios separados.

## Protocolo definido antes dos ensaios

As configurações estão em `resultados/predeclared_protocol.json` e em `scenario.json` de cada tentativa. Ganhos, alvos, tolerâncias e critérios abaixo são escolhas desta prática, não valores prescritos pelo professor. O mesmo controlador foi executado nos cinco casos.

| Parâmetro | Distância ρ | Rumo α |
|---|---:|---:|
| Kp | 0,8 | 2,2 |
| Ki | 0,03 | 0,05 |
| Kd | 0,08 | 0,15 |
| Constante do filtro da derivada | 0,12 s | 0,12 s |
| Limite absoluto da integral | 1 m·s | 1 rad·s |
| Saída limitada | 0–0,15 m/s | −0,8–0,8 rad/s |

O giro recebe prioridade se `|α| > 0,55 rad`, com velocidade linear zero, e o avanço volta a ser permitido quando `|α| < 0,20 rad`. A histerese evita alternância excessiva entre estados. A chegada exige `ρ ≤ 0,035 m` em odom por pelo menos 0,5 s, mantendo comando zero nesse intervalo; depois são mantidos zeros por mais 1,2 s. Não há orientação final desejada: o alvo é apenas XY.

Foi definido antes dos testes um limite diagnóstico de **0,08 m para o erro físico**, medido pela pose observada do simulador e alinhado à origem de odom. Essa referência avalia o resultado; não alimenta o PID. Para confirmar parada física, foram exigidas velocidades XY e yaw abaixo de 0,005 m/s e 0,005 rad/s na janela final de meio segundo.

Na revisão prévia, o limite linear inicialmente proposto de 0,18 m/s foi reduzido a 0,15 m/s para respeitar o conjunto das duas rodas em qualquer combinação de comandos. O envelope final implica `(0,15 + 0,08 × 0,8)/0,033 = 6,485 rad/s`, abaixo do `maxVelocity` oficial de 6,67 rad/s. Essa alteração ocorreu antes de qualquer simulação desta prática e foi registrada no protocolo final. Os ganhos não foram ajustados por tentativa e erro com esses resultados.

## Controle e atualização temporal

Para o alvo `(x*, y*)`, o controlador calcula `ρ = hypot(x* − x, y* − y)` e `α = wrap(atan2(y* − y, x* − x) − yaw)`. O wrap usa `atan2(sin α, cos α)`. P, I e D são calculados tanto para distância como para rumo.

O período de atualização vem da diferença entre timestamps de odometria. A primeira atualização usa o último stamp observado no warmup; `dt_origin_stamp_ns` preserva essa origem. A derivada começa em zero. No canal angular, a diferença entre erros também é normalizada por wrap antes de dividir por dt.

O filtro da derivada é `Dfiltrado ← Dfiltrado + β × (Dbruto − Dfiltrado)`, com `β = dt/(0,12 + dt)`. A integral candidata é limitada, e sua atualização é rejeitada quando aprofundaria a saturação da saída. A integral linear fica congelada durante o giro prioritário; os estados do PID são zerados ao entrar no assentamento final ou em um terminal. Os logs preservam a integral antes, candidata e depois, a razão do anti-windup, derivadas, P/I/D, soma anterior à saturação e saída aplicada.

O callback de odometria atualiza a última medição aceita; um timer de parede de 20 ms executa controle e watchdog. Apenas uma nova amostra com timestamp diferente atualiza o PID. Nos intervalos sem amostra nova, o último comando é republicado, sem integrar novamente o mesmo erro.

Sem odometria inicial, o comando é zero. Há warmup de 0,6 s; limite de 0,5 s para idade da entrada pelo relógio monotônico e pelo tempo simulado; prazo de 45 s simulado nos casos normais e guarda de parede de 85 s. Timeout ou entrada obsoleta causam zero e um estado terminal. O evento registra qual relógio disparou o watchdog. Os testes não injetaram NaN, quaternion inválido ou retrocesso do relógio; as defesas desses casos não constituem evidência experimental de robustez.

## Modelo, odometria e independência da avaliação

O modelo físico e os assets oficiais foram copiados da prática `lidar_odom_2026-10-18`, sem modificar a pasta anterior. As fontes originais `.source`, URLs e hashes estão em `assets/manifest.json`. O ambiente tem chão de 14 × 14 m, sem obstáculos, passo de simulação de 20 ms e seed 199. O dispositivo físico LDS-01 permanece montado no modelo, mas a aquisição e o publicador do LiDAR estão desativados. Nenhuma pose foi imposta durante a navegação.

O adaptador `pid_odom_driver.py` lê os PositionSensors das rodas e publica `nav_msgs/Odometry`, TF e clock, preservando a integração validada na prática anterior. Raio das rodas: 0,033 m; separação nominal: 0,160 m; separação efetiva da odometria: `0,160 × 1,112 = 0,17792 m`. O fator 1,112 vem do YAML oficial já instalado, preservado em `assets/ros2control_source.yml`, sem ajuste aos ensaios PID. A atuação das rodas usa a separação nominal do modelo.

O frame odom começa em `(0,0,0)` no primeiro par de encoders finitos. A pose é integrada por arco diferencial exato; a truth não corrige nem substitui a estimativa. A avaliação de posição usa apenas o alinhamento XY/yaw da truth inicial com odom. As covariâncias publicadas são placeholders zero sem estimação de incerteza, não uma declaração de precisão perfeita.

Os headers de odometria, TF e `/clock` são construídos com o tempo simulado do Webots. O controlador lê esse tempo explicitamente e usa timer de parede, sem depender de `use_sim_time` no relógio interno do nó. O monotônico é registrado separadamente nas recepções e comandos. Essa separação permite medir a reação à perda da entrada sem confundir epoch de parede com tempo simulado.

## Resultados

| Caso | Alvo XY em odom | Terminal | Erro final odom | Erro físico final | Percurso físico |
|---|---|---|---:|---:|---:|
| straight | (1,2; 0) m | ARRIVED | 0,02827 m | 0,02811 m | 1,17189 m |
| diagonal | (1,2; 1,0) m | ARRIVED | 0,02751 m | 0,02677 m | 1,53579 m |
| behind | (−0,8; −0,6) m | ARRIVED | 0,02806 m | 0,02727 m | 0,97326 m |
| odom_loss | (1,2; 0) m | ODOM_STALE | 0,76231 m | 0,76206 m | 0,43794 m |
| short_timeout | (3,0; 0) m | TIMEOUT | 2,79608 m | 2,79606 m | 0,20394 m |

Os dois últimos casos foram interrompidos deliberadamente antes de chegar; seus erros finais elevados são esperados. O caso traseiro começou com giro no lugar e acumulou aproximadamente 2,526 rad de rotação física antes de concluir o percurso. Os canais I e D tiveram contribuições não nulas nas trajetórias nominais; no caso reto, o erro angular estimado foi zero e, por isso, as parcelas angulares ficaram zero apesar dos ganhos não nulos.

Na perda de odometria, o controlador passou a rejeitar intencionalmente as mensagens após 3 s desde a primeira recepção. O publisher continuou ativo e todos os dados recebidos foram registrados com motivo de rejeição. O robô já havia percorrido **0,33243 m** antes da injeção. A última odometria aceita tinha stamp **3,06 s**; a injeção começou em **3,08 s**; o watchdog monotônico disparou com idade de **0,51298 s**. O primeiro comando zero ocorreu **0,51413 s** após a recepção da última medição aceita. Isso é latência de comando; a imobilidade foi verificada separadamente nos dados físicos posteriores.

O timeout curto foi configurado para 2 s após a primeira odometria; o terminal ocorreu em t = 2,08 s. Todos os casos mantiveram observação por mais de 1 s após o terminal. Na última janela de meio segundo, a maior velocidade XY entre os cinco ensaios foi inferior a **3,5 × 10⁻⁷ m/s** e a maior velocidade de yaw inferior a **1,0 × 10⁻¹⁰ rad/s**. Esses valores numéricos próximos de zero são do simulador, não uma precisão prometida em hardware.

A maior velocidade angular comandada a uma roda foi 5,27173 rad/s, abaixo do limite oficial. O mundo livre isola o controle de posição; esta prática não testa obstáculos, mudanças de atrito, rampas, ruído de odometria, cargas externas ou alvos móveis. Não demonstra sintonia ótima, estabilidade global para qualquer configuração ou desempenho físico real.

## Arquivos e reprodução

`resultados/selected_runs.json` aponta as cinco execuções definitivas:

- `attempts/20261018T210056Z_straight`
- `attempts/20261018T210113Z_diagonal`
- `attempts/20261018T210132Z_behind`
- `attempts/20261018T210149Z_odom_loss`
- `attempts/20261018T210158Z_short_timeout`

Cada pasta contém mundo, URDF, parâmetros, snapshots dos scripts, comandos de lançamento, versões, logs ROS, odometria completa, TF, clock, encoders e truth nativos, eventos e cada etapa do PID. Os JSONL usam linhas completas; não há truncamento dos dados. Em `resultados/<caso>/`, `trajectory.csv` reúne todos os passos nativos alinhados e `telemetry.csv` reúne cada atualização do controlador e seus termos. `resultados/summary.json` contém as métricas e 59 verificações do executor.

`resultados/provenance_checks.json` registra 35 verificações de proveniência e os hashes dos 152 arquivos das execuções. Foram confirmados os mesmos scripts principais em todos os cenários, a declaração anterior aos ensaios e os assets/calibração preservados. `resultados/process_cleanup.json` confirma que nenhum dos 15 grupos de processos próprios permaneceu ativo após o término. A auditoria independente consta em `AUDITORIA_INDEPENDENTE.md` e `.json`, quando finalizada pelo revisor.

O ambiente usado foi Ubuntu 24.04.5 LTS no WSL, ROS Jazzy, Webots R2025a, `webots_ros2_driver` e `webots_ros2_turtlebot` 2025.0.0, `rclpy` 7.1.12 e `tf2_ros` 0.36.23. As versões completas e comandos estão em cada `execution.json`. O domínio ROS foi 199, com descoberta restrita a localhost, tópicos `/mestrado_pid/` e porta Webots 14919. O runner criou grupos próprios e encerrou somente esses grupos. Não houve instalação, reinício de sistema, uso de hardware ou alteração de simulações alheias.

Para regenerar apenas os CSVs e métricas, execute `python scripts/summarize_pid.py`. Para verificar os hashes e, no WSL, a limpeza, execute `python scripts/verify_pid_artifacts.py`. Essas etapas não executam nova simulação. Para um novo ensaio intencional no ambiente já instalado, carregue `/opt/ros/jazzy/setup.bash` e execute `python3 scripts/run_pid.py --scenario all`, ou escolha um dos nomes acima. O runner cria novas subpastas, preserva as anteriores e atualiza a seleção dos casos concluídos com êxito. Os paths do mundo são regenerados a partir da pasta local.

Esta etapa mantém seus arquivos dentro da pasta da prática. A integração ao Obsidian e à pasta MestradoPUC é feita pelo integrador do projeto.
