# Atividade 03 — TF2 e mapa acumulado

## Objetivo

Configurar e visualizar os referenciais da base, sensor e rodas; converter o LiDAR entre referenciais; acumular pontos em `odom` enquanto o robô se move.

## Desenvolvimento

Na montagem **Gazebo**, um modelo didático de quatro rodas reproduz os offsets dos slides. Há oito frames e sete arestas; a pose observada do simulador ancora a base em `world`. No experimento móvel **Webots/TurtleBot3**, a odometria é calculada pelos encoders e o coletor consulta a TF no instante de aquisição de cada scan. Os pontos são acumulados em `odom`, preservando a separação entre controle e referência de avaliação.

Uma transformação converte o ponto por rotação e translação: `p_destino = R × p_origem + t`. É necessário conhecer origem, destino e timestamp; um erro nesses elementos pode produzir um mapa visualmente plausível e incorreto.

**Escolha do simulador:** o slide "Simuladores" do SRI03 (Prof. Marco Antonio Simões Teixeira, PUCPR) diz: "Durante a disciplina, utilizaremos o Gazebo, por ser o mais utilizado em projetos com o ROS2; Fiquem à vontade para utilizar outros simuladores!". O mesmo slide cita o Webots entre as opções. Por isso a montagem dos frames roda no Gazebo e a acumulação em `odom` no Webots R2025a.

## Código-fonte

- [build_world.py](frames/scripts/build_world.py): modelo de quatro rodas.
- [tf_experiment.py](frames/scripts/tf_experiment.py): publicação e consultas TF.
- [map_collector.py](acumulacao/scripts/map_collector.py): scan e transformação temporal.
- [odom_driver.py](acumulacao/scripts/odom_driver.py): odometria por encoders.
- [run_mapping.py](acumulacao/scripts/run_mapping.py): execução e coleta do percurso.

## Instruções de execução

```bash
source /opt/ros/jazzy/setup.bash
python3 atividades/03_tf2/frames/scripts/run_experiment.py
export WEBOTS_HOME=/caminho/para/webots
python3 atividades/03_tf2/acumulacao/scripts/run_mapping.py
```

Para consultar TF numa execução ativa, use `ros2 run tf2_ros tf2_echo odom base_link`, no mesmo domínio ROS configurado pelo executor. Os referenciais disponíveis variam entre o modelo de quatro rodas e o TurtleBot3.

## Resultados e evidências

![Mapa de pontos em odom](acumulacao/resultados/mapa_acumulado_odom.png)

O histórico registra 168 consultas TF em três poses e, no percurso móvel, **363 scans, 108.842 pontos e 4,650 m observados no simulador**. A auditoria dos dados foi recalculada na integração. Consulte [montagem](frames/README_EXECUCAO.md), [acumulação](acumulacao/README_EXECUCAO.md) e [conferência](../../evidencias/conferencia_atividades_1_a_5/resultado.json).

## Discussão

O mapa acumulado é uma nuvem de pontos em odometria, com possível deriva; não é SLAM nem prova de localização global. O modelo Gazebo de quatro rodas e o TurtleBot3 são plataformas distintas. A referência do simulador serve para avaliação e não deve ser apresentada como sensor disponível em um robô físico.
