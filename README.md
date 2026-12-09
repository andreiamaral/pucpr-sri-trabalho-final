# Sistemas Robóticos Inteligentes — trabalho final

**Andrei Dal Canton do Amaral** · PUCPR / PPGIa · Professor Marco Antonio Simões Teixeira

Implementações, demonstrações e evidências das seis atividades práticas da disciplina. A organização acompanha o enunciado de **Desenvolvimento e Defesa das Atividades Práticas**: compreender o problema, explicar o código, reproduzir os resultados e defender as decisões técnicas.

![Missão Nav2: quatro destinos sequenciais](evidencias/nav2/trajetoria.png)

## Atividades

| Nº | Atividade e documentação | Tecnologias | Evidência |
|---|---|---|---|
| 01 | [ROS 2 e Turtlesim](atividades/01_ros2_turtlesim/README.md) | Python, tópicos, pose, controle realimentado | Quadrado, alvo XY e verificações de parada; nova execução em 07/11/2026 |
| 02 | [LiDAR e navegação reativa](atividades/02_lidar_navegacao/README.md) | LaserScan, Gazebo, TurtleBot3/Webots | Conversão XY, gráfico 2D e desvio; auditoria recalculada |
| 03 | [TF2 e acumulação em odom](atividades/03_tf2/README.md) | TF2, Gazebo, Webots | Árvore de frames, transformação temporal e mapa de pontos; auditoria recalculada |
| 04 | [PID, Fuzzy e controle híbrido](atividades/04_pid_fuzzy/README.md) | ROS 2, encoders, Mamdani, LiDAR | Três controladores, chegadas, comutação e interrupções; auditoria recalculada |
| 05 | [Visão e detecção de objetos](atividades/05_visao_yolo/README.md) | YOLO12n, PyTorch, CUDA, ROS 2 | Teste retido e replay; nova inferência em 07/11/2026 na RTX 5080 |
| 06 | [Nav2: quatro destinos](atividades/06_nav2/README.md) | Gazebo Harmonic, AMCL, NavigateToPose | Metas enviadas uma a uma, posição acompanhada e resultados registrados |

## Começar

Ambiente principal: **Ubuntu 24.04, ROS 2 Jazzy e Python 3.12**. O desenvolvimento foi executado no WSL2; os comandos abaixo são Linux, dentro de uma cópia local deste repositório.

```bash
bash scripts/install_ros_dependencies.sh
source /opt/ros/jazzy/setup.bash
bash atividades/06_nav2/run.sh
```

O último comando gera o cenário e o mapa, compila o pacote `sri_nav2_mission`, inicia Gazebo/Nav2 e executa a missão. Os novos resultados ficam em `evidencias/nav2/<UTC>/`. Para abrir também a janela do Gazebo, use `bash atividades/06_nav2/run.sh --gui` em uma sessão com display gráfico.

Cada outra atividade tem suas próprias dependências e comandos no README. As práticas com Webots precisam de **R2025a**, com `WEBOTS_HOME` apontando para sua instalação. A visão possui instruções separadas para a rede neural e a GPU.

## Verificar

```bash
python3 scripts/check_project.py
python3 -m unittest discover \
  -s atividades/06_nav2/nav2_ws/src/sri_nav2_mission/test -v
python3 atividades/06_nav2/scripts/verify_run.py
```

O segundo comando precisa do pacote Python no caminho: use o overlay ROS compilado (`source atividades/06_nav2/nav2_ws/install/setup.bash`) ou defina `PYTHONPATH=atividades/06_nav2/nav2_ws/src/sri_nav2_mission`. O workflow `.github/workflows/verify.yml` foi preparado para executar a verificação estrutural e os testes do sequenciamento; **a simulação e a GPU são verificadas localmente**, com logs preservados.

**Situação da CI:** as duas execuções do `verify.yml` (07/11/2026) falharam antes de executar qualquer passo (job encerrado em cerca de 2 s, sem passos registrados e sem log disponível no GitHub). Causa em análise; não há indicação de falha nos testes. Os três comandos acima foram executados de novo num clone limpo em 09/12/2026 (Python 3.13, sem ROS) e passaram.

## Evidências e limites

- [Resultados do Nav2, critérios e tentativas](evidencias/nav2/RELATORIO.md).
- Apresentação da defesa (09/12/2026), com roteiro: https://andreiamaral.github.io/pucpr-sri-defesa/apresentacao/
- O artigo da disciplina acompanha esta entrega como documento à parte (ainda sem URL pública).
- [Conferência das práticas existentes](evidencias/conferencia_atividades_1_a_5/resultado.json): recalcula auditorias dos dados históricos; não representa nova simulação desses experimentos.
- [Matriz dos requisitos](docs/MATRIZ_REQUISITOS.md) e [roteiro de defesa](docs/DEFESA.md).
- [Proveniência das cópias](docs/proveniencia_integracao.json): origem, SHA-256 e adaptações de portabilidade. Os originais permanecem na pasta acadêmica de origem.

Os experimentos em Gazebo, Webots e turtlesim têm modelos, referenciais e unidades diferentes. Todos os resultados são de **simulação ou inferência em imagens**; não demonstram execução em robô físico. O mapa usado no Nav2 é gerado a partir da geometria conhecida do cenário, com localização AMCL; não foi produzido por SLAM.

Os READMEs históricos dentro dos experimentos preservam datas e condições de suas versões. Para executar a integração, siga os READMEs das seis atividades e os scripts ativos. Caminhos antigos em logs são evidência histórica, não dependência de instalação.

## Organização

```text
atividades/01_ros2_turtlesim/   # observador, quadrado e alvo
atividades/02_lidar_navegacao/  # cartesiano e reativa
atividades/03_tf2/             # frames e acumulação
atividades/04_pid_fuzzy/       # PID, Fuzzy e híbrido
atividades/05_visao_yolo/      # detector e replay ROS
atividades/06_nav2/            # mundo, mapa e pacote de missão
evidencias/                    # auditorias e novas execuções
docs/                          # requisitos, defesa e proveniência
scripts/                       # instalação e verificações
.github/workflows/             # CI de estrutura e lógica
```

## Entrega e autoria

Entrega prevista pelo link GitHub na plataforma da disciplina, acompanhada de apresentação e defesa. **Envio ao AVA, acesso do professor, defesa e nota não são comprovados pela existência deste repositório.** O prazo absoluto da entrega prática não foi informado no enunciado recebido.

As implementações foram desenvolvidas com assistência de IA. O autor deverá compreender, reproduzir e defender as soluções, inclusive as adaptações e limitações registradas. Componentes externos e recursos mantêm seus autores e licenças: consulte [NOTICE.md](NOTICE.md).
