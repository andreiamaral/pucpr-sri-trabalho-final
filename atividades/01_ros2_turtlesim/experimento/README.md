# Aula 02 — quadrado e controle de posição no turtlesim

Execução local em **18/10/2026, 14:26–14:27 (America/Sao_Paulo)**. As duas atividades foram implementadas e executadas em ROS 2 Jazzy no Ubuntu 24.04/WSL2 existente. Não houve instalação de pacotes nem acesso a robô físico. Este registro comprova uma prática assistida; não registra envio, entrega ou avaliação do professor.

## Enunciado e interpretação

Fonte: `Aula02-ROS2.pdf`, páginas 31–32, preservado em `integracao_mestrado/obsidian_staging/Obsidian/Andrei Amaral/07 Assets/Mestrado PUC/SRI/Slides/`. A extração textual correspondente está em `Textos dos slides/Texto integral - Aula02-ROS2.md`.

- Página 31, atividade 1: observar a comunicação com as ferramentas CLI; escrever um nó Python que assina `/turtle1/pose` e imprime posição/orientação; publicar em `/turtle1/cmd_vel` para desenhar um quadrado.
- Página 32, atividade 2: receber uma posição `(x,y)` e fazer a tartaruga chegar até ela.

O professor não especifica lado, alvo, ganhos, tolerância, tempo ou algoritmo nesse enunciado. Para tornar esta prática reproduzível, foram escolhidos: quadrado de lado **2**, alvo **(2,8)**, tolerância **0,05**, limite de velocidade linear **2**, limite angular **3 rad/s** e prazo de **55 s** para o quadrado e **30 s** para o alvo. Coordenadas, comprimentos e velocidades lineares são **unidades internas do turtlesim**, sem equivalência física demonstrada.

O controlador usa realimentação proporcional de posição e orientação, com saturação e bloqueio de avanço enquanto o erro angular excede 0,08 rad. Não é um controlador PID. O quadrado usa quatro pontos sequenciais; a orientação final não foi definida como objetivo. O alvo é recebido pelos argumentos `--x` e `--y`.

## Resultados observados

Os **4 cenários e 22 verificações de aceitação passaram**. Fonte verificável: [result.json](results/20261018T172638Z/result.json).

| Cenário | Resultado | Evidência numérica |
| --- | --- | --- |
| Quadrado, lado 2 | Concluído; quatro pontos alcançados | 899 amostras; erro final 0,04593; duração do controlador 12,03 s |
| Posição (2,8) | Concluído | 494 amostras; erro final 0,04504; duração do controlador 5,13 s |
| Prazo intencional de 0,6 s | Interrompido com estado `timeout` | 252 amostras; comando zero e imobilidade final confirmados |
| Simulador ausente no início | Recusado com `pose_unavailable` | 0 amostras; nenhum comando de movimento; espera de aproximadamente 5 s |

Os erros finais foram calculados a partir do **último ponto registrado pelo observador independente**. Os erros no instante de chegada aos quatro vértices do quadrado ficaram entre 0,04970 e 0,04974. Os valores finais ligeiramente menores decorrem de amostras posteriores ao comando de parada.

Nos três cenários com simulador, as **32 amostras do último meio segundo** apresentaram deslocamento máximo e velocidades linear/angular iguais a zero. A evidência confirma a parada durante esse intervalo; não demonstra segurança funcional para hardware.

![Trajetos observados](results/20261018T172638Z/trajetos.png)

O gráfico é derivado dos CSV, não uma captura da interface do turtlesim. [Versão SVG](results/20261018T172638Z/trajetos.svg).

## Código e arquivos

- [pose_observer.py](src/pose_observer.py): assina a pose, imprime `(x,y,theta)` periodicamente e salva todas as amostras em CSV.
- [position_controller.py](src/position_controller.py): executa quadrado ou alvo, aplica limites e publica zero ao encerrar.
- [run_lab.py](run_lab.py): cria namespaces próprios, executa os quatro cenários, coleta CLI e logs e encerra exclusivamente os processos que criou.
- [plot_trajectories.py](plot_trajectories.py): gera PNG/SVG dos CSV já gravados, sem executar ROS.
- [Resultados completos](results/20261018T172638Z/result.json): critérios, namespaces, hashes dos scripts executados, erros, durações e verificações.
- Em cada pasta de cenário: `controller.json` com comandos, estados e pontos; `trajectory.csv` com pose observada; logs do simulador, observador e controlador. Nos cenários com simulador também há `nodes.log`, `pose_topic.log` e `velocity_topic.log`.

A CLI confirmou três nós no cenário do quadrado, um publicador e dois assinantes para `turtlesim/msg/Pose`, e um publicador/um assinante para `geometry_msgs/msg/Twist`.

## Reproduzir

No Ubuntu WSL já instalado, a partir desta pasta:

```bash
source /opt/ros/jazzy/setup.bash
python3 run_lab.py
```

Cada execução usa uma pasta nova em `results/`, identificada pelo horário UTC. Não reutilize o domínio 186 simultaneamente para outro experimento. A descoberta foi restrita à máquina, os nós receberam namespace próprio e a interface Qt ficou em modo `offscreen`. Os tópicos do enunciado ganham esse prefixo de namespace apenas para isolar o teste.

Para estudar interativamente, em um terminal Ubuntu com o ROS carregado, execute `ros2 run turtlesim turtlesim_node`. Em outros dois terminais igualmente carregados, execute os scripts abaixo a partir desta pasta, encerrando os processos ao terminar:

```bash
python3 src/pose_observer.py --output pose_estudo.csv
python3 src/position_controller.py --mode target --x 2 --y 8 --output alvo_estudo.json
```

Para o quadrado, substitua a segunda linha por `python3 src/position_controller.py --mode square --side 2 --output quadrado_estudo.json`. Esses exemplos interativos não foram executados com janela visível nesta rodada. Os argumentos devem permanecer dentro da área segura implementada, `[0,5;10,5]` em ambos os eixos.

## Limites e próxima prática

- Os cenários exercitaram um quadrado e um alvo, partindo da posição inicial padrão. Não cobrem todo o espaço de posições nem robustez a perturbações.
- O teste `sem_pose` cobre **indisponibilidade inicial**. A proteção de perda de pose durante o movimento está implementada, mas não foi injetada nem validada nessa condição.
- Não houve avaliação visual do desenho na GUI, comparação de controladores, teste com obstáculos ou controle de robô físico.
- `ROS_LOCALHOST_ONLY` foi utilizado junto da configuração local e gerou aviso de depreciação; o ROS informou que respeitou a restrição local. Isso não impediu os testes.
- Todos os processos criados pelo executor terminaram. A consulta posterior não encontrou processos de exercício, `turtlesim_node` ou daemon ROS remanescentes.
- Próxima prática pedagógica: o aluno executar com janela visível, explicar por que o avanço aguarda alinhamento e variar alvo, ganhos e tolerância, registrando a diferença. Isso não deve ser contabilizado como já realizado.

As evidências históricas de instalação, pub/sub, Docker e overlay do dia 17 foram preservadas. Este exercício não altera os materiais originais do professor.
