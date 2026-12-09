# Atividade 01 — ROS 2 e Turtlesim

## Objetivo

Implementar comunicação por tópicos, observar posição/orientação, desenhar um quadrado automaticamente e conduzir a tartaruga até um alvo `(x,y)`.

## Desenvolvimento

O observador assina `turtlesim/msg/Pose`. O controlador publica `geometry_msgs/msg/Twist`, calcula distância e erro angular para o alvo, satura a velocidade e aguarda alinhamento antes de avançar. O quadrado é uma sequência de quatro vértices; o alvo isolado usa o mesmo controle proporcional. Não é um PID completo. As posições e velocidades lineares usam **unidades internas do turtlesim**.

## Código-fonte

- [pose_observer.py](experimento/src/pose_observer.py): recebe pose, mostra valores e registra CSV.
- [position_controller.py](experimento/src/position_controller.py): alvos, erros, comandos e estados terminais.
- [run_lab.py](experimento/run_lab.py): inicia quatro cenários isolados, acompanha os resultados e encerra os próprios processos.

## Instruções de execução

```bash
source /opt/ros/jazzy/setup.bash
cd atividades/01_ros2_turtlesim/experimento
python3 run_lab.py
```

Para demonstração interativa, execute `ros2 run turtlesim turtlesim_node` em um terminal e, em outro terminal com ROS carregado, `python3 src/position_controller.py --mode square --side 2 --output quadrado.json`. Para uma coordenada, use `--mode target --x 2 --y 8 --output alvo.json`. O observador pode ser executado com `python3 src/pose_observer.py --output pose.csv`.

Para observar a comunicação entre os nós pela linha de comando, como pede a prática, use outro terminal com o ROS carregado e o `turtlesim_node` em execução:

```bash
ros2 node list                    # nós ativos (ex.: /turtlesim)
ros2 topic list                   # tópicos, incluindo /turtle1/pose e /turtle1/cmd_vel
ros2 topic echo /turtle1/pose     # posição (x, y) e orientação (theta) publicadas pelo turtlesim
```

O `run_lab.py` também executa `ros2 node list` e `ros2 topic info` dos tópicos de pose e velocidade durante o ensaio automático (linhas 60–62).

## Resultados e evidências

Em **07/11/2026**, nova execução aprovou quadrado, alvo, timeout e ausência inicial de pose. Os erros finais foram **0,04661** e **0,04691**, abaixo da tolerância de 0,05. Houve comando zero e parada observada. Consulte [resultado novo](experimento/results/20261107T224910Z/result.json), CSVs e logs nessa pasta. O ensaio automático usa interface offscreen; os CSVs representam mensagens ROS efetivamente recebidas.

O [relatório histórico](experimento/README.md) preserva a execução anterior e o detalhamento do método.

## Discussão

Saturação limita o comando; a prioridade de giro evita avançar na direção errada. A chegada depende de tolerância, não de igualdade exata. Os testes não cobrem todo alvo possível, obstáculos ou hardware. Timeout e indisponibilidade inicial de pose são situações distintas de chegada.
