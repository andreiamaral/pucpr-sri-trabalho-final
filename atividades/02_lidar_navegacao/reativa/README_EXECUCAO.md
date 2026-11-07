# A03-2 — TurtleBot3 com velocidade nominal fixa e desvio por LiDAR

Execução em 18/10/2026. Os cinco cenários selecionados passaram em **52 verificações funcionais**. Foram preservados **663 LaserScans completos**, a trajetória real do simulador, contatos, comandos enviados, estados e tentativas anteriores. O registro selecionado está em `resultados/summary.json` e os caminhos de cada execução estão em `resultados/selected_runs.json`.

## Simulador, modelo e interface

Esta prática utiliza **Webots R2025a**, diferente da prática anterior de conversão cartesiana feita no Gazebo. O SRI03 permite outros simuladores. O modelo é o **TurtleBot3 Burger oficial da Cyberbotics**, com geometria, rodas, massa, juntas e colisões preservadas. Não havia `turtlebot3_gazebo` instalado; havia Webots e `webots_ros2_turtlebot`, porém seus mundos referenciavam PROTOs externos ausentes do cache.

Foram copiados somente os arquivos oficiais R2025a necessários: 50 recursos, com URL de origem e hashes em `assets/manifest.json`. Os arquivos `.source` preservam os bytes originais. Nos PROTOs executados, a única edição foi trocar referências `webots://` por caminhos relativos locais. O mundo de ensaio usa objetos geométricos locais e não solicita modelos remotos durante a simulação. Nenhum pacote de sistema foi instalado e os exemplos anteriores foram preservados. As licenças originais permanecem nos modelos; recursos identificados como licenciados para uso com Webots continuam destinados a esse uso.

Ambiente: Ubuntu 24.04.5 LTS no WSL2; Python 3.12.3; ROS 2 Jazzy; `webots_ros2_driver` 2025.0.0. As versões exatas estão em `resultados/environment.json`. O Webots foi executado com servidor gráfico virtual, sem renderização da janela principal e `LIBGL_ALWAYS_SOFTWARE=1`; não se atribui aceleração à RTX nesta prática.

O plugin oficial `Ros2Lidar` do `webots_ros2_driver` publicou mensagens **`sensor_msgs/msg/LaserScan` reais da simulação**, assinadas pelo controlador ROS externo. Não foram construídos scans a partir da lista de obstáculos. A interface local `wheel_driver.py` somente recebe `geometry_msgs/msg/Twist`, aplica cinemática diferencial às rodas e publica a telemetria de avaliação. A geometria oficial possui raio de roda 0,033 m e separação de rodas 0,16 m:

```text
velocidade_roda_esquerda = (v − 0,08·ω) / 0,033
velocidade_roda_direita  = (v + 0,08·ω) / 0,033
```

Tópicos isolados: `/mestrado_desvio/scan`, `/mestrado_desvio/cmd_vel` e `/mestrado_desvio/ground_truth`. A descoberta ROS foi limitada a localhost, com domínios 188–191 por cenário e portas Webots 14880–14883. Nenhum Gazebo foi iniciado nesta prática. Todos os processos da execução usaram grupos próprios, e a verificação final confirmou que nenhum deles permaneceu ativo (`resultados/process_cleanup.json`).

## Controle realizado

A velocidade linear nominal é **0,15 m/s enquanto o robô avança**. Para segurança, o robô para a translação durante o desvio e recebe comando angular de **±0,65 rad/s**. Essa é a interpretação explícita de velocidade fixa adotada: comando de avanço constante, com estados separados de giro e parada. A velocidade física observada pode variar por aceleração, atrito e integração numérica. A auditoria independente encontrou mediana de velocidade física de avanço de 0,15 m/s e mediana angular nos giros próxima de ±0,58486 rad/s; o comando angular é um setpoint, não uma igualdade garantida com a velocidade física.

Cada feixe é localizado usando `θᵢ = angle_min + i·angle_increment`, normalizado para [−π,π]. O driver publicado tem **incremento angular negativo**; o código não presume índice zero à frente nem incremento positivo. Os setores de decisão são frontal [−25°,25°], esquerdo [30°,110°] e direito [−110°,−30°]. A menor distância válida de cada setor é utilizada.

- O robô entra em giro quando o setor frontal chega a **0,60 m** ou menos.
- O lado escolhido é aquele com maior distância livre; a direção permanece travada durante esse giro.
- O avanço só é retomado quando a frente alcança **0,85 m**. Essa diferença é a histerese, que evita alternância rápida entre giro e avanço.
- `+Infinity` representa ausência de retorno até o alcance máximo e é tratado como `range_max` apenas na decisão. A mensagem bruta mantém `Infinity`.
- Valores NaN, −Infinity e fora do intervalo válido são rejeitados; falta de dados válidos em um setor gera parada.
- Um timer de parede de 50 ms verifica a idade da última recepção aceita. Após **0,50 s sem atualização**, comanda velocidade linear e angular zero. Esse timer funciona independentemente da chegada de scans.
- A interface das rodas tem ainda um watchdog de 0,50 s para ausência de comandos.

As decisões de desvio não usam posição, mapa, coordenadas das caixas nem uma trajetória programada. A pose publicada pelo Supervisor foi usada para avaliação, duração máxima do ensaio e agendamento explícito da falha de teste. A função de seleção do lado utiliza somente os setores LiDAR. Não há alvo de navegação; depois de contornar um obstáculo, o robô continua no rumo livre encontrado.

## Cenários e resultados

O sensor LDS-01 está em `(-0,03; 0; 0,173) m` no referencial da base, tem 360 feixes e alcance nominal de 0,12 a 3,5 m. Foi configurado com **ruído zero**, para isolar a lógica de desvio. Cada cenário tem configuração e mundo preservados em `config.json` e `scenario.wbt`.

Nos cenários com obstáculo, a caixa frontal tem centro `(1,3; 0; 0,25) m` e dimensões `(0,4; 0,6; 0,5) m`. Uma barreira lateral de `(1,4; 0,3; 0,5) m`, centrada em `(0,7; ±0,55; 0,25) m`, oferece a saída oposta. O teste aprovado exige ultrapassar `x = 1,62 m`, isto é, a face posterior da caixa mais uma margem de 0,12 m para a base. Isso evita considerar um simples giro parado como desvio concluído.

| Cenário | Percurso (m) | Evidência principal | Resultado |
|---|---:|---|---|
| Livre | 1,103936 | Avanço sem giro; desvio lateral inferior a 0,1 mm | Aprovado |
| Frente bloqueada, saída esquerda | 3,396161 | Girou à esquerda, retomou 2,843746 m de avanço e chegou a X=2,060405 m | Aprovado |
| Frente bloqueada, saída direita | 3,399156 | Girou à direita, retomou 2,855738 m de avanço e chegou a X=2,029111 m | Aprovado |
| Perda de scan após movimento | 0,575936 | Percorreu 0,515425 m antes da injeção; watchdog comandou parada 0,386575 s depois | Aprovado |
| Ausência inicial de scan aceito | 0,0000025 | Nenhum comando de movimento; deslocamento numérico de acomodação da física | Aprovado |

A perda de scan foi **injetada por software**: as mensagens continuaram chegando e sendo registradas, mas deixaram de atualizar a entrada aceita pelo controlador. Isso testa o comportamento diante de entrada ausente; não é uma falha física de sensor. No ensaio após movimento, 38 scans foram aceitos antes do bloqueio. Depois da parada e 0,2 s de acomodação, o percurso residual medido foi cerca de `9,7×10⁻⁸ m`.

Todos os cenários terminaram com comandos zero e velocidade física próxima de zero. Nos cenários de desvio, a menor folga conservadora foi **0,185221 m à esquerda** e **0,199349 m à direita**. Ela foi calculada a partir do centro da base até os retângulos dos obstáculos, subtraindo um círculo de raio 0,12 m que contém a projeção do robô em postura ereta. O maior desvio de vertical observado foi 0,889°. São verificações nas amostras registradas, não uma prova de segurança contínua para qualquer cena.

O Supervisor registrou os contatos completos, incluindo os descendentes do robô. Houve até cinco contatos normais com o piso. **Não foram observados contatos acima de Z=0,025 m**. Essa classificação de contato com obstáculo é uma heurística; por isso foi complementada pela análise geométrica de folga, e os contatos brutos foram preservados para revisão independente.

## Relógios e correção preservada

Há três bases de tempo diferentes:

1. `LaserScan.header.stamp`: relógio ROS de parede, em epoch, nesta configuração do driver.
2. `ground_truth.t_sim`: segundos de simulação Webots.
3. `wall_elapsed` e idade de scan: relógio monotônico local, usado pelo watchdog.

O primeiro teste de perda de scan misturava o epoch do header com o tempo de simulação. Isso ativou a injeção antes de o robô avançar e **não validou o requisito de perda após movimento**. A tentativa `attempts/20261018T180459Z/scan_loss` foi mantida, excluída dos resultados selecionados e substituída pela execução corrigida em `attempts/20261018T180722Z/scan_loss`. O teste de ausência inicial também foi repetido com a versão corrigida.

Na correção, o agendamento da falha usa o tempo de simulação recebido pela telemetria. O header original permanece intacto. Os novos scans registram `ground_truth_sim_time_on_receipt`; o evento de injeção distingue `t_sim` de `scan_stamp_ros_s`. Cada tentativa tem snapshots dos scripts executados e hashes, de modo que a correção não reescreve o histórico.

## Arquivos de evidência

Cada cenário possui:

- `scans.jsonl`: todas as mensagens LaserScan recebidas, completas, com indicação de aceitação ou rejeição deliberada para controle.
- `ground_truth.jsonl`: posição, orientação, velocidade global, velocidades aplicadas às rodas e lista de contatos por passo.
- `commands.jsonl`: cada comando com estado, setores e idade do scan.
- `telemetry.csv`: visão conjunta para gráficos e auditoria.
- `events.json`: mudanças de estado e injeção de falha.
- `config.json`, `scenario.wbt`, `robot.urdf`: configuração executada.
- `controller_summary.json`, `execution.json`, `summary.json`: término, comandos de lançamento, limpeza e resultados.
- Logs de Webots, driver e controlador.

`resultados/metricas_cenarios.csv` resume os resultados. `resultados/provenance_checks.json` confirmou **62 verificações de integridade** dos recursos oficiais e snapshots. A auditoria independente dos cinco cenários selecionados aprovou **81 verificações** em `AUDITORIA_INDEPENDENTE.json`, recalculando setores, geometria, folga, contatos, postura e parada a partir dos dados brutos. Seu relatório permanece separado dos resultados produzidos pelo executor.

## Repetição e limites

No WSL, carregue `/opt/ros/jazzy/setup.bash` e execute `scripts/run_scenarios.py` com Python 3. O runner cria automaticamente uma **nova pasta com timestamp** em `attempts/`, preservando as anteriores. Para selecionar um cenário, use, por exemplo, `--scenarios front_exit_left`. O código depende dos recursos já presentes em `assets/`, portanto não precisa baixar modelos durante o ensaio. Os cenários têm duração simulada de 3–25 s e limite adicional de tempo de parede; a limpeza só atinge os grupos criados pelo runner.

O resumo seleciona explicitamente as execuções deste estudo em `summarize_runs.py`. Para incorporar uma nova execução, revise esses caminhos e gere um resumo novo, mantendo a distinção entre tentativa e resultado aceito.

Esta implementação é uma prática didática de desvio reativo em simulação. Não demonstra navegação até um destino, planejamento de rotas, recuperação de armadilhas ou desempenho em todas as geometrias. O watchdog atual testa ausência de atualizações recebidas; não detecta replay de mensagens nem timestamps congelados. O ruído zero, os obstáculos estáticos, a cobertura frontal limitada e a aproximação conservadora de base devem ser considerados antes de qualquer extensão para situações mais complexas ou hardware físico.
