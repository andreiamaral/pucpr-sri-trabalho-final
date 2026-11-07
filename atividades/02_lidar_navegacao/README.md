# Atividade 02 — LiDAR e navegação reativa

## Objetivo

Ler/processar LiDAR, converter medidas polares em XY, gerar gráfico 2D e mover o TurtleBot3 com velocidade definida e desvio por LiDAR.

## Desenvolvimento

Para o feixe `i`, `θ = angle_min + i × angle_increment`, `x = r cos(θ)` e `y = r sen(θ)`. Retornos não finitos ou fora do alcance são tratados antes da representação. O teste cartesiano usa um sensor estático no **Gazebo**. A navegação usa **TurtleBot3 Burger oficial no Webots R2025a**, com ROS 2: a direção resulta dos setores do scan, sem receber a pose real do simulador como entrada de decisão.

O avanço nominal é **0,15 m/s**. Durante giro e proteção, a velocidade linear é zero; a velocidade definida não significa translação constante durante toda a manobra.

## Código-fonte

- [convert_scan.py](cartesiano/convert_scan.py): filtragem e conversão cartesiana.
- [coleta Gazebo](cartesiano/capture/run_capture.py) e [plot](cartesiano/plot_lidar.py).
- [reactive_controller.py](reativa/scripts/reactive_controller.py): estados de navegação e watchdog.
- [run_scenarios.py](reativa/scripts/run_scenarios.py): mundos, cinco cenários e coleta.

## Instruções de execução

```bash
source /opt/ros/jazzy/setup.bash
python3 atividades/02_lidar_navegacao/cartesiano/capture/run_capture.py
python3 atividades/02_lidar_navegacao/cartesiano/convert_scan.py \
  atividades/02_lidar_navegacao/cartesiano/dados/laserscan_gazebo_20scans.json \
  --output atividades/02_lidar_navegacao/cartesiano/resultados
python3 atividades/02_lidar_navegacao/cartesiano/plot_lidar.py atividades/02_lidar_navegacao/cartesiano/resultados
export WEBOTS_HOME=/caminho/para/webots
python3 atividades/02_lidar_navegacao/reativa/scripts/run_scenarios.py
```

Os gráficos precisam de `python3-matplotlib`; a execução Webots usa as dependências da [instalação](../../scripts/install_ros_dependencies.sh). Novas tentativas ficam em `reativa/attempts/`.

## Resultados e evidências

![LiDAR cartesiano](cartesiano/resultados/lidar_cartesiano_2d.png)

O registro histórico contém 20 scans de 720 feixes; o gráfico mostra 634 retornos válidos de uma varredura. Os scans são idênticos por ser uma cena estática sem ruído. A navegação registra cinco cenários: livre, dois lados de desvio, perda de scan e ausência inicial. Consulte [cartesiano](cartesiano/README.md), [navegação](reativa/README_EXECUCAO.md) e [auditoria recalculada](../../evidencias/conferencia_atividades_1_a_5/resultado.json).

## Discussão

O processamento cartesiano e a navegação são dois experimentos, em simuladores distintos. Distância LiDAR, distância ao centro do robô e folga do corpo são medidas diferentes. O algoritmo é reativo, sem objetivo global ou planejamento Nav2; demonstrar a parada sem sensor faz parte da análise de funcionamento.
