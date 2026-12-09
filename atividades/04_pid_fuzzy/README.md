# Atividade 04 — PID, Fuzzy e híbrido com LiDAR

## Objetivo

Controlar a posição do TurtleBot3 com PID, repetir com Fuzzy e combinar PID de posição com Fuzzy de desvio, alternando pela distância dos obstáculos.

## Desenvolvimento

Os três experimentos usam TurtleBot3 Burger / Webots R2025a / ROS 2 Jazzy. O PID calcula os erros de distância e rumo, mantém integral limitada e derivada filtrada e satura as saídas. O controlador Fuzzy utiliza sistemas Mamdani para os dois canais, sem substituir a inferência por uma equação proporcional. O híbrido conserva PID em espaço livre e usa as regras Fuzzy de desvio quando o LiDAR exige a troca, com histerese e paradas em perda de dados.

As regras e parâmetros são escolhas de implementação documentadas; não são valores obrigatórios atribuídos ao professor. O controle recebe odometria por encoders e LiDAR; a referência do simulador é usada para avaliação.

**Escolha do simulador:** o slide "Simuladores" do SRI03 (Prof. Marco Antonio Simões Teixeira, PUCPR) diz: "Durante a disciplina, utilizaremos o Gazebo, por ser o mais utilizado em projetos com o ROS2; Fiquem à vontade para utilizar outros simuladores!". O mesmo slide cita o Webots entre as opções. Por isso os três controladores rodam no Webots R2025a.

## Código-fonte

- [pid_controller.py](pid/scripts/pid_controller.py): P/I/D, erros, saturação e chegada.
- [fuzzy_engine.py](fuzzy/scripts/fuzzy_engine.py) e [fuzzy_controller.py](fuzzy/scripts/fuzzy_controller.py): pertinências, regras, defuzzificação e estado.
- [hybrid_controller.py](hibrido/scripts/hybrid_controller.py), [pid_core.py](hibrido/scripts/pid_core.py) e [avoid_engine.py](hibrido/scripts/avoid_engine.py): comutação e velocidades.
- Executores `scripts/run_pid.py`, `scripts/run_fuzzy.py` e `scripts/run_hybrid.py` nas respectivas pastas.

## Instruções de execução

```bash
source /opt/ros/jazzy/setup.bash
export WEBOTS_HOME=/caminho/para/webots
python3 atividades/04_pid_fuzzy/pid/scripts/run_pid.py --scenario all
python3 atividades/04_pid_fuzzy/fuzzy/scripts/run_fuzzy.py --scenario all
python3 atividades/04_pid_fuzzy/hibrido/scripts/run_hybrid.py --scenario all
```

Executar sequencialmente preserva o isolamento dos domínios ROS de cada executor. Consulte os relatórios detalhados para os protocolos de comparação, unidades e intervalos de medição.

## Resultados e evidências

As auditorias foram recalculadas: **160 verificações no PID, 214 no Fuzzy e 242 no híbrido**, nos dados históricos. Os erros físicos finais dos destinos nominais foram 2,68–2,81 cm no PID, 2,80–2,84 cm no Fuzzy e 3,32–3,49 cm no híbrido. Os desvios registram as trocas PID → Fuzzy → PID.

[PID](pid/README_EXECUCAO.md) · [Fuzzy e comparação](fuzzy/README_EXECUCAO.md) · [Híbrido](hibrido/README_EXECUCAO.md) · [Conferência](../../evidencias/conferencia_atividades_1_a_5/resultado.json).

## Discussão

Um resultado próximo do alvo não estabelece superioridade universal. Diferentes tempos devem usar a mesma origem de medição. PID completo no TurtleBot3 é distinto do exemplo extra do turtlesim com ganho integral zero. A aplicação MATLAB/FIS dos slides não foi reproduzida; o enunciado final exige Fuzzy sem fixar essa ferramenta.
