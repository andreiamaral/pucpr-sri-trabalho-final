# Atividade 02 — LiDAR e navegação reativa

## Objetivo

Ler/processar LiDAR, converter medidas polares em XY, gerar gráfico 2D e mover o TurtleBot3 com velocidade definida e desvio por LiDAR.

## Desenvolvimento

Para o feixe `i`, `θ = angle_min + i × angle_increment`, `x = r cos(θ)` e `y = r sen(θ)`. Retornos não finitos ou fora do alcance são tratados antes da representação. O teste cartesiano usa um sensor estático no **Gazebo**. A navegação usa **TurtleBot3 Burger oficial no Webots R2025a**, com ROS 2: a direção resulta dos setores do scan, sem receber a pose real do simulador como entrada de decisão.

O avanço nominal é **0,15 m/s**. Durante giro e proteção, a velocidade linear é zero; a velocidade definida não significa translação constante durante toda a manobra.

**Escolha do simulador:** o slide "Simuladores" do SRI03 (Prof. Marco Antonio Simões Teixeira, PUCPR) diz: "Durante a disciplina, utilizaremos o Gazebo, por ser o mais utilizado em projetos com o ROS2; Fiquem à vontade para utilizar outros simuladores!". O mesmo slide cita o Webots entre as opções. Por isso a coleta cartesiana roda no Gazebo e a navegação reativa no Webots R2025a.

## Código-fonte

- [convert_scan.py](cartesiano/convert_scan.py): filtragem e conversão cartesiana.
- [coleta Gazebo](cartesiano/capture/run_capture.py) e [plot](cartesiano/plot_lidar.py).
- [reactive_controller.py](reativa/scripts/reactive_controller.py): estados de navegação e watchdog.
- [run_scenarios.py](reativa/scripts/run_scenarios.py): mundos, cinco cenários e coleta.

## Instruções de execução

```bash
source /opt/ros/jazzy/setup.bash
python3 atividades/02_lidar_navegacao/cartesiano/run_practice.py
export WEBOTS_HOME=/caminho/para/webots
python3 atividades/02_lidar_navegacao/reativa/scripts/run_scenarios.py
# Reprocessar o scan nativo do TurtleBot3 já preservado:
python3 atividades/02_lidar_navegacao/reativa/scripts/plot_cartesian_scan.py
```

Os gráficos precisam de `python3-matplotlib`; a execução Webots usa as dependências da [instalação](../../scripts/install_ros_dependencies.sh). Novas tentativas ficam em `reativa/attempts/`.

O executor cartesiano cria `cartesiano/attempts/<UTC>/`, copia o coletor e o mundo para essa pasta, coleta as medidas e chama a conversão com uma pasta de saída nova. Assim preserva os dados e gráficos históricos já versionados. O conversor recusa deliberadamente sobrescrever um diretório de resultados não vazio.

## Resultados e evidências

![LiDAR cartesiano](cartesiano/resultados/lidar_cartesiano_2d.png)

O registro histórico contém 20 scans de 720 feixes; o gráfico mostra 634 retornos válidos de uma varredura. Os scans são idênticos por ser uma cena estática sem ruído. A navegação registra cinco cenários: livre, dois lados de desvio, perda de scan e ausência inicial. Consulte [cartesiano](cartesiano/README.md), [navegação](reativa/README_EXECUCAO.md) e [auditoria recalculada](../../evidencias/conferencia_atividades_1_a_5/resultado.json).

Também foi convertida uma varredura **nativa do TurtleBot3** preservada na navegação: [gráfico no referencial do sensor](reativa/resultados/turtlebot3_cartesiano.png), [CSV XY](reativa/resultados/turtlebot3_cartesiano.csv) e [metadados/checagem inversa](reativa/resultados/turtlebot3_cartesiano.json). Esse produto usa os ângulos da mensagem, incluindo o incremento negativo do sensor Webots; é reprocessamento dos dados de 18/10, sem nova navegação. A coleta cartesiana estática foi reexecutada em 07/11 pelo novo executor, com 20 scans e 634 pontos válidos na varredura escolhida.

## Discussão

O processamento cartesiano e a navegação são dois experimentos, em simuladores distintos. Distância LiDAR, distância ao centro do robô e folga do corpo são medidas diferentes. O algoritmo é reativo, sem objetivo global ou planejamento Nav2; demonstrar a parada sem sensor faz parte da análise de funcionamento.
