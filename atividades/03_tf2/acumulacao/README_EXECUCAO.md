# A04-2 — LiDAR acumulado no referencial odom

Execução realizada em 18/10/2026, na pasta `attempts/20261018T203622Z`. O TurtleBot3 Burger percorreu fisicamente **4,650 m no Webots**, desviou por LiDAR e produziu **363 scans, com 108.842 pontos válidos acumulados em odom**. Todos os pontos foram transformados com a TF consultada no timestamp exato da aquisição. A parada final foi observada na velocidade real do simulador.

O enunciado de SRI4-TF, página 35, pede mover o robô coletando dados do LiDAR convertidos para Odom e apresentar os pontos. A fonte preservada está em `fontes/SRI4-TF-pagina-035.txt` e `.png`. A execução cumpriu esse recorte com odometria de encoders. A prática anterior de montagem estática no Gazebo permanece separada.

## Modelo e ambiente executados

Foi usado o modelo oficial **TurtleBot3Burger.proto do Webots R2025a**, com o dispositivo oficial `RobotisLds01`, já disponível localmente. As dependências foram copiadas para `assets/`; apenas os endereços de assets foram remapeados para arquivos locais. As fontes originais `.source`, URLs e SHA-256 constam em `assets/manifest.json`. Nenhuma geometria do Burger foi adaptada para reproduzir o modelo didático de quatro rodas da prática anterior.

O mundo `attempts/20261018T203622Z/scenario.wbt` tem chão plano, quatro paredes e duas caixas com posições conhecidas. A geometria portátil está em `resultados/geometry.json`, em coordenadas world. O robô começou na origem, com passo físico de 20 ms. O LiDAR foi configurado com ruído zero. Não foram impostas poses durante o percurso e não foi executada trajetória por pontos de referência.

O controlador reagiu aos setores do scan: velocidade linear nominal de 0,15 m/s ao avançar, giro no lugar com comando angular de ±0,65 rad/s, limiares frontal de 0,60 m para iniciar o desvio e 0,85 m para retomar o avanço. O watchdog de recepção usa relógio monotônico e para após 0,5 s sem entrada. Pose e geometria dos obstáculos não determinam a direção do desvio. Foram observados três giros e retomadas de avanço. Os comandos são referências; a velocidade física não é uma identidade matemática com o comando.

## Odometrias, frames e tempos

A árvore publicada é `odom → base_link → lidar_link`. A primeira aresta é dinâmica, estimada exclusivamente pelos encoders `left wheel sensor` e `right wheel sensor`. A segunda é estática, com translação `[-0,03; 0; 0,173] m` e rotação identidade. A altura do LiDAR resulta do slot de 0,153 m mais a translação de 0,020 m do dispositivo oficial.

O raio das rodas usado na integração é 0,033 m. A separação geométrica nominal é 0,160 m; a separação efetiva da odometria é **0,160 × 1,112 = 0,17792 m**. O multiplicador 1,112 é o valor já instalado no YAML oficial de `webots_ros2_turtlebot`, preservado em `assets/ros2control_source.yml`, e não foi ajustado aos resultados deste ensaio. Sua proveniência consta em `assets/odometry_parameter_source.json`.

A origem de odom foi definida no primeiro par de encoders finitos, em **t = 0,02 s**, com x = y = yaw = 0. Cada incremento das rodas gera `ds = (dl + dr)/2` e `dtheta = (dr − dl)/0,17792`; a atualização usa o arco exato da cinemática diferencial, com forma numericamente estável perto de zero. Encoders não finitos ou tempo não crescente provocam parada dos motores e erro explícito. Esses tratamentos foram inspecionados em código; não foram injetados defeitos nesta coleta.

O arquivo `odom_origin.json` preserva a pose world inicial apenas para comparação. A referência truth é alinhada por XY e yaw iniciais com odom, mas nunca corrige a integração dos encoders. Para avaliar os pontos de referência, foi usada a matriz 3D completa observada no simulador, incluindo inclinação e altura do corpo. O mapa odom continua sendo uma estimativa planar.

O adaptador publica `/clock`, odometria, TF e LaserScan com timestamps construídos a partir do **tempo simulado do Webots**. O relógio de parede do nó não define seus headers. O relógio monotônico é reservado a watchdogs, esperas e duração de parede. O coletor usa `lookup_transform(odom, lidar_link, Time.from_msg(scan.header.stamp))`: não há consulta pela transformação mais recente nem substituição silenciosa quando faltam dados.

## Aquisição e conversão do LiDAR

O driver ROS do Webots fornece a conexão com o robô. Um plugin local, `scripts/odom_driver.py`, lê a imagem nativa de alcance com `getRangeImage` e publica `sensor_msgs/LaserScan`. O publicador automático do LiDAR está desativado no URDF para evitar duas origens de dados. Os alcances são medições efetivas do simulador, não pontos calculados a partir das caixas do cenário.

O sensor tem 360 raios, campo de visão de 6,28318 rad, faixa nominal de 0,12–3,5 m e período de aquisição de 100 ms. Cada imagem é lida e publicada apenas no passo programado, uma vez por aquisição. O registro `sensor_acquisitions.jsonl` confirma 363 atualizações únicas de 0,1 até 36,3 s, sem amostra antiga republicada com timestamp novo.

A geometria angular segue os centros de pixel do motor do Webots para LiDAR fixo: `incremento = −FOV/N`, `angle_min = FOV/2 − FOV/(2N)` e `angle_max = −FOV/2 + FOV/(2N)`. O incremento é negativo. Essa escolha difere da convenção de extremos do plugin ROS oficial e está fundamentada na [implementação do Webots R2025a](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/src/webots/nodes/WbLidar.cpp). Os valores finais em `LaserScan` têm a precisão float32 da mensagem.

A imagem é tratada como aquisição instantânea: `time_increment = 0` e `scan_time ≈ 0,1 s`. Não se alega compensação de distorção de um LiDAR físico que varre sequencialmente. Para cada raio aceito, `theta_i = angle_min + i × angle_increment`, `x = range × cos(theta_i)`, `y = range × sin(theta_i)`, z = 0; a transformação composta no mesmo timestamp leva esse ponto a odom.

O coletor valida frame, metadados finitos, limites, incremento angular e número de raios; deduplica por frame e timestamp; preserva o índice original do feixe. NaN, infinitos e valores fora do intervalo inclusivo são descartados com motivo. A correspondência com truth é necessária neste experimento para a coluna de avaliação; não participa do cálculo de odom. Uma ausência de TF ou do pareamento não usa dados de outro instante: permanece pendente e termina como falha explícita após o prazo.

## Resultados e limites observados

| Medida | Resultado |
|---|---:|
| Scans adquiridos, recebidos e transformados | 363 / 363 / 363 |
| Raios registrados | 130.680 |
| Pontos finitos dentro da faixa | 108.842 |
| Raios `Infinity` descartados | 21.838 |
| Duplicatas de scan ou ponto | 0 |
| Falhas de transformação | 0 |
| Distância percorrida por encoders / truth | 4,647 / 4,650 m |
| Deslocamento líquido observado | 4,222 m |
| Giro absoluto acumulado observado | 1,993 rad |
| Deriva final de posição / orientação | 0,02464 m / 0,01559 rad |
| Folga mínima pelo círculo conservador de raio 0,12 m | 0,1724 m |
| Contatos registrados com obstáculos | 0 |
| Células de 0,10 m atingidas por pontos de superfície | 384 |

As 384 células são bins de pontos observados, não área livre navegável, grade de ocupação ou percentual de completude. A nuvem preserva observações da mesma superfície em instantes diferentes. O método não executa SLAM, fechamento de ciclo, Nav2 nem localização global.

O desvio de posição final de 2,46 cm quantifica a diferença entre encoders e truth após esse percurso. As covariâncias da mensagem Odometry são placeholders zero, sem estimação de incerteza: não representam certeza perfeita. A inclinação máxima do corpo foi de 0,889°. A auditoria também conferiu os contatos brutos contra os volumes conhecidos dos obstáculos, além da heurística de altura usada durante a coleta. Os resultados não são uma garantia universal de ausência de colisão.

O residual abaixo é a distância de cada ponto à face XY mais próxima dos obstáculos conhecidos. Ele avalia a nuvem perante o cenário; não é o erro matemático da transformação nem uma avaliação completa de um mapa de ocupação.

| Referência para os mesmos alcances | Mediana | RMSE | P95 | Máximo |
|---|---:|---:|---:|---:|
| TF de encoders em odom | 0,00693 m | 0,01344 m | 0,02796 m | 0,55090 m |
| Pose 3D observada, só para avaliação | 0,00031 m | 0,01058 m | 0,02489 m | 0,55094 m |
| Sensor ancorado na pose inicial | 0,42775 m | 0,67125 m | 1,31746 m | 1,91823 m |

O contraexemplo `sensor_anchored_initial`, utilizado na figura comparativa, aplica a extrínseca fixa `(x_lidar − 0,03; y_lidar)` mas ignora o movimento do robô. Há também a referência auxiliar `untransformed_local`, que usa o sensor puro sem extrínseca e tem RMSE de 0,66640 m. Os dois resultados estão separados por nome e definição em `summary.json` e não devem ser confundidos.

Foram preservados **20 pontos** da projeção truth com residual acima de 5 cm, **6 acima de 10 cm** e **4 acima de 20 cm**. O maior ocorre em t = 3,6 s, feixe 315, junto a um salto entre alcances vizinhos de 0,56 e 2,15 m. Os maiores resíduos também existem usando truth, portanto não se explicam apenas pela deriva dos encoders. Artefatos de borda ou renderização são hipóteses compatíveis com os dados, mas a causa não foi demonstrada. `outlier_diagnostics.json` mantém os pontos e seus vizinhos; nenhum foi retirado do mapa por essa inspeção.

## Janelas de captura e parada

O mapper recebeu 363 scans entre 0,1 e 36,3 s. O controlador registrou 360 entre 0,1 e 36,0 s; eles são exatamente o prefixo dos 363. A diferença decorre da ordem de encerramento: o controlador termina, o produtor é parado, e então os callbacks pendentes do mapper são drenados. Não há três scans perdidos do mapa.

Os logs nativos de encoders e truth têm 1.818 passos desde 0,02 s. `/clock`, odometria e TF dinâmica capturados têm 1.815 mensagens desde 0,08 s, após descoberta inicial do ROS. Todos os timestamps de scans, a partir de 0,1 s, têm clock, odometria e TF correspondentes registrados. A TF estática foi recebida uma vez com a QoS própria de transformações estáticas.

A ordem de comando foi parada no fim da janela de 35 s, mantendo zeros antes do encerramento. A velocidade real máxima na última meia janela de segundo foi menor que 1,8 × 10⁻⁷ m/s em XY e 5,9 × 10⁻¹¹ rad/s em yaw. Houve movimento e parada física observados, além de publicação de comandos zero.

## Evidências, verificações e reprodução

| Arquivo | Conteúdo |
|---|---|
| `resultados/selected_run.json` | Identifica a única execução selecionada |
| `attempts/20261018T203622Z/` | Mundo, URDF, snapshots executados, todos os dados e logs brutos |
| `resultados/points_odom.csv` | Tempo, scan, índice de raio, ângulo, alcance, coordenadas locais, odom e truth |
| `resultados/trajectory.csv` | Trajetórias estimada/observada, deriva, velocidades reais e contatos |
| `resultados/coverage.csv` | Acumulação por scan e células de superfície observadas |
| `resultados/summary.json` | 16 verificações do executor, métricas e definições |
| `resultados/provenance_checks.json` | 12 verificações de proveniência, hashes de todos os arquivos da execução, versões e janelas |
| `resultados/process_cleanup.json` | Inspeção posterior dos grupos de processos próprios |
| `AUDITORIA_INDEPENDENTE.json` | 46 verificações por recálculo independente |

A auditoria recalculou todos os pontos sem importar as funções do executor: o maior erro numérico da conversão foi de 1,83 × 10⁻¹⁵ m. Esse erro de ponto flutuante é distinto dos resíduos de superfície acima. Os 46 critérios da auditoria, 16 do executor e 12 de proveniência passaram. Não houve tentativa malsucedida nesta prática; a execução selecionada e seus snapshots permanecem intactos.

O ambiente foi Ubuntu 24.04.5 LTS no WSL, ROS Jazzy, Webots R2025a, `webots_ros2_driver` 2025.0.0, `webots_ros2_turtlebot` 2025.0.0, `rclpy` 7.1.12 e `tf2_ros` 0.36.23. As versões completas dos pacotes estão em `execution.json` e `provenance_checks.json`. O mundo executado tem SHA-256 `9796448a582df123ce33ad177172c6a92bbe10d712ad0b5e617a31f8ef7159f1`; o YAML oficial preservado tem `a03a1082e4ccd6b6a3bd358c7f228ce5cb467e781f34c780b9b5ee9b44c7a457`.

Para recalcular somente as estatísticas, execute `scripts/summarize_mapping.py`, `scripts/diagnose_surface_outliers.py` e `scripts/finalize_documentation.py` com Python e NumPy disponíveis. O segundo e terceiro scripts não alteram os scans nem os pontos. O primeiro reconstitui a trajetória derivada com as mesmas fontes. `scripts/verify_artifacts.py` verifica hashes; no WSL também inspeciona processos. A auditoria independente pode ser repetida por `audit_mapping.py`.

Para um novo ensaio intencional no mesmo ambiente instalado, o ponto de entrada é `scripts/run_mapping.py`, executado após carregar `/opt/ros/jazzy/setup.bash`. Ele cria uma nova subpasta em `attempts`, copia os scripts executados e preserva a anterior; atualiza a seleção e derivados apenas se a coleta terminar com êxito. Os caminhos de assets do mundo são locais, por isso a regeneração pelo runner é necessária se a pasta for movida. Não é necessário repetir a simulação para consultar este resultado.

O ensaio usou ROS_DOMAIN_ID 198, descoberta localhost, tópicos `/mestrado_mapa/` e porta Webots 14898. O runner criou sessões de processo próprias e encerrou somente seus grupos. A inspeção posterior confirmou ausência dos grupos 676, 679, 681 e 756. Nenhum pacote foi instalado, nenhum sistema reiniciado e nenhuma outra simulação foi encerrada.

Esta etapa gerou evidências e arquivos dentro da pasta da prática. A integração ao Obsidian e à pasta MestradoPUC é realizada separadamente pelo integrador do projeto.
