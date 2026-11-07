# Matriz de requisitos do trabalho final

Fonte: enunciado de Desenvolvimento e Defesa das Atividades Práticas recebido por Andrei em 07/11/2026. Os READMEs apresentam implementação, instruções e discussão; os dados de execução são separados dos comprovantes de entrega acadêmica.

| Bloco | Requisitos cobertos | Código / evidência principal |
|---|---|---|
| 1 | Nós e tópicos; leitura XY/θ; quadrado; alvo XY | `atividades/01_ros2_turtlesim/experimento/src/`; nova execução em `results/20261107T224910Z` |
| 2 | TurtleBot3; processamento de LiDAR; polar/cartesiano; gráfico 2D; velocidade definida e desvio | `atividades/02_lidar_navegacao/cartesiano/` e `reativa/`; dados e auditorias |
| 3 | Frames; transformações da base/sensores/rodas; LiDAR entre referenciais; pontos em odom durante movimento | `atividades/03_tf2/frames/` e `acumulacao/`; TF e mapa de pontos |
| 4 | PID de posição; Fuzzy de posição; PID/Fuzzy híbrido; alternância pela distância LiDAR | `atividades/04_pid_fuzzy/{pid,fuzzy,hibrido}/scripts/`; três auditorias recalculadas |
| 5 | Detector; demonstração em imagens/vídeo; discussão de resultados | `atividades/05_visao_yolo/`; teste retido e novo replay ROS/CUDA |
| 6 | TurtleBot3/Nav2; localização/navegação; pacote com quatro metas; acompanhar posição; enviar próxima após chegada | `atividades/06_nav2/nav2_ws/src/sri_nav2_mission/`; ação, odom/TF e dados Gazebo |

## Documentação e defesa

- README principal identifica autor, disciplina, tecnologias e as seis atividades.
- Cada README contém objetivo, desenvolvimento, código-fonte, execução, resultados/evidências e discussão.
- Resultados de simulação, auditoria documental e inferência em imagens são identificados separadamente.
- Código e comandos precisam ser explicados pelo autor; a defesa poderá incluir alteração de parâmetros.
- O link GitHub deve ser enviado na plataforma da disciplina; o repositório deve estar acessível ao professor.
- PDF separado é dispensado pelo enunciado. Prazo absoluto da entrega e horário da defesa não foram informados.

## Limites conhecidos

As práticas 2–4 preservam diferentes modelos e simuladores. A coleta cartesiana e a árvore de quatro rodas são Gazebo; a navegação, acumulação e controladores históricos usam Webots/TurtleBot3. O novo Nav2 usa TurtleBot3/Gazebo. A detecção utiliza um dataset adaptado e imagens estáticas. O mapa do novo cenário Nav2 é gerado da geometria conhecida, sem SLAM.
