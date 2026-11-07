# A05-3 — PID de posição e desvio Fuzzy com LiDAR no TurtleBot3

Execução em 18/10/2026, entre 23:07:50 e aproximadamente 23:10:08 UTC. Os seis cenários terminaram na primeira tentativa, com a mesma configuração. Houve chegada nas três navegações e parada nos três testes de falha. As tentativas completas estão preservadas; não houve repetição nem ajuste de sintonia depois de observar esses resultados.

O item 3 da página 19 de SRI5 pede combinar PID de posição e Fuzzy para desvio conforme a distância dos obstáculos. As fontes da aula estão em `fontes/`, e a interpretação e a revisão independente em `METODO_E_CRITERIOS.md` e `AUDITORIA_INDEPENDENTE.*`. Ganhos, metas, regras, limiares, obstáculos e critérios deste ensaio são escolhas locais declaradas em `resultados/predeclared_protocol.json`, antes da primeira execução; não são parâmetros prescritos pelo professor.

## Resultado medido

O tempo da tabela começa na primeira atualização efetiva do controle e termina no evento terminal. O erro físico usa a posição observada no simulador, alinhada à origem inicial da odometria, apenas para avaliação.

| Cenário | Terminal | Tempo de controle (s) | Percurso físico (m) | Erro final odom / físico (cm) | Folga conservadora mínima (cm) |
|---|---|---:|---:|---:|---:|
| livre | ARRIVED | 17,34 | 2,367 | 3,415 / 3,318 | sem obstáculo |
| desvio à esquerda | ARRIVED | 37,44 | 3,417 | 3,314 / 3,444 | 8,391 |
| desvio à direita | ARRIVED | 37,64 | 3,427 | 3,345 / 3,488 | 9,021 |
| perda de LiDAR | SCAN_STALE | 2,66 | 0,396 | não chegou | sem obstáculo |
| perda de odometria | ODOM_STALE | 2,88 | 0,432 | não chegou | sem obstáculo |
| tempo limite curto | TIMEOUT | 1,40 | 0,210 | não chegou | sem obstáculo |

Os três casos de chegada ficaram dentro de 3,5 cm em odometria por 0,5 s e abaixo do limite diagnóstico físico de 8 cm. Em ambos os obstáculos houve uma transição PID→AVOID e uma AVOID→PID, seguida da aproximação final e parada. O deslocamento físico em AVOID foi 1,165 m à esquerda e 1,180 m à direita: os desvios incluíram avanço real, não somente giro. Foram registradas 938 e 954 avaliações Fuzzy, respectivamente. Nenhum caso acionou a sobreposição de emergência; esse ramo está implementado, mas não foi validado dinamicamente por este conjunto.

Nenhum ponto de contato do robô foi associado ao volume de um obstáculo. A monitoração permaneceu ativa, registrando também os contatos normais com o chão. A menor folga foi calculada entre o centro real do robô e o contorno XY das caixas, subtraindo um círculo conservador de raio 0,12 m. O mínimo alcance do LiDAR não foi usado como folga do corpo. A inclinação máxima observada foi 0,889°; a auditoria verifica se o envelope do modelo continua coberto por esse raio.

`resultados/summary.json` reúne 87 verificações do executor, todas aprovadas; `resultados/provenance_checks.json` reúne 44 verificações de preservação/configuração, todas aprovadas. O ensaio numérico prévio do inferenciador teve 8 verificações aprovadas em 1.681 pares de entradas (`inference_contract_checks.json`). O parecer independente detalha os recálculos e seus próprios limites.

## Plataforma e origem das medições

Foi usado o TurtleBot3 Burger oficial do Webots R2025a, com os PROTOs locais e respectivas fontes preservados em `assets/`. `assets/manifest.json` contém 50 entradas com hashes das fontes e das cópias locais. O ambiente é Ubuntu 24.04.5 em WSL, ROS 2 Jazzy e `webots_ros2_driver` 2025.0.0; as versões exatas dos pacotes estão em cada `execution.json` e na proveniência consolidada. Não houve instalação de dependências ou uso de robô físico.

O adaptador `hybrid_driver.py` usa os encoders `PositionSensor` reais do simulador e publica `nav_msgs/Odometry`. A integração diferencial por arco usa raio de roda 0,033 m e separação efetiva 0,17792 m, resultante de 0,16 × 1,112. O multiplicador vem do YAML oficial instalado, preservado com caminho, versão e hash em `assets/odometry_parameter_source.json` e `ros2control_source.yml`; não foi estimado a partir destes percursos. O comando dos motores usa a separação geométrica nominal de 0,16 m. A primeira dupla válida de encoders define odom=(0,0,0); a pose real inicial é guardada somente para alinhar a avaliação.

O LiDAR LDS-01 é habilitado no Webots e lido por `getRangeImage`, sem gerar alcances a partir das caixas declaradas. Cada aquisição nativa gera uma única mensagem `sensor_msgs/LaserScan`, a cada 100 ms, com 360 raios, alcance 0,12–3,5 m e ruído configurado como zero. Os ângulos correspondem aos centros dos pixels do motor Webots: incremento = −FOV/N e início = FOV/2 + incremento/2. Esse contrato difere da convenção de extremos do plugin ROS genérico, por isso o adaptador próprio registra os parâmetros efetivos em `sensor_config.json`.

O sensor fixo fornece uma imagem instantânea no passo de aquisição; `time_increment=0` e `scan_time=0,1 s`. Não há alegação de deskew de um sensor físico rotativo. A extrínseca rígida base→LiDAR é (−0,03; 0; 0,173) m, quaternion identidade, derivada dos PROTOs Burger/LDS. `/tf` e `/tf_static` são preservados, mas o controlador usa odometria e a extrínseca local conhecida diretamente.

Timestamps de sensores e odometria e `/clock` vêm do tempo Webots; o timer do controlador usa relógio de parede. Cada atualização PID usa a diferença medida entre stamps de odometria, com origem explícita em `dt_origin_stamp_ns`. Os watchdogs avaliam tanto a idade monotônica de recepção quanto a idade simulada, e registram qual condição disparou. Não se presume que `use_sim_time` esteja ativo no timer.

O assinante de comandos do adaptador usa KEEP_LAST com profundidade 1, para consumir o comando mais recente. Essa alteração é local a esta prática; os exercícios PID, Fuzzy e LiDAR anteriores permanecem intactos. A velocidade máxima de roda registrada foi 5,443 rad/s, abaixo do limite 6,67 rad/s do modelo. A covariância da odometria não foi estimada: os zeros das matrizes ROS são placeholders, não prova de incerteza nula.

## PID e troca de modo

No modo PID, os erros são distância `rho` e rumo `alpha=wrap(atan2(dy,dx)−yaw)`. Os ganhos são:

| Canal | Kp | Ki | Kd | Tau do filtro D | Integral limitada | Saída |
|---|---:|---:|---:|---:|---:|---|
| linear | 0,8 | 0,03 | 0,08 | 0,12 s | ±1 | 0 a 0,15 m/s |
| angular | 2,2 | 0,05 | 0,15 | 0,12 s | ±1 | ±0,8 rad/s |

A derivada angular usa diferença com wrap e inicia em zero; o filtro exponencial usa beta=dt/(tau+dt). Há anti-windup condicional: a integração é bloqueada quando amplia a saturação. O alinhamento prioritário entra quando |alpha|>0,55 rad e libera avanço quando |alpha|<0,20 rad. A integral linear fica congelada durante alinhamento. As memórias PID são zeradas ao mudar entre PID e AVOID, ao entrar em settling e ao terminar; os canais PID não integram durante AVOID.

Os setores são frontal ±25°, esquerdo +60° a +120° e direito −120° a −60°. O índice de cada raio mantém seu ângulo real, inclusive incremento negativo. Cada setor usa o menor alcance válido; +Infinity representa ausência de retorno até o máximo do sensor. NaN, −Infinity e valores fora do intervalo são descartados; exige-se ao menos 50% de cobertura válida em cada setor. Metadados, frames e stamps são validados antes do uso.

A entrada em AVOID ocorre quando a frente está abaixo de 0,65 m **e** o corredor local até a meta está bloqueado, ou quando a frente cai abaixo de 0,28 m. O sentido é escolhido pelo setor lateral mais aberto; empate escolhe esquerda. Esse sentido fica travado durante a manobra. A saída exige frente acima de 0,85 m e corredor livre continuamente por 0,4 s, depois de pelo menos 0,6 s em AVOID. O evento registra o scan causador, aberturas laterais, índices bloqueadores, duração e reset do PID.

O corredor não usa o mapa das caixas: projeta os pontos do scan para a base com x=r cos(theta)−0,03 e y=r sin(theta), e depois na direção da meta calculada pela odometria. Há bloqueio para 0<distância longitudinal<rho e |distância lateral|<0,20 m. Só se declara livre se a meta estiver dentro do alcance (`rho+0,03<=range_max`) e não houver pontos bloqueadores. A largura é uma escolha conservadora local, não uma garantia universal para qualquer geometria ou erro de sensor.

O scan mais recente e a odometria atual podem ter stamps distintos: esta é uma aproximação reativa sem compensação do movimento entre aquisição e decisão. Nos percursos nominais, a maior idade simulada usada foi 0,10 s. A idade de cada etapa fica no log; a auditoria recalcúla setores e corredor usando exatamente os dados referenciados.

## Inferência Fuzzy de desvio

O Fuzzy é Mamdani verdadeiro: AND=min, implicação=min, agregação=max e centroide numérico. Suas entradas são a menor distância frontal e a menor distância do lado do obstáculo, oposto ao sentido travado de desvio. Não usa o erro da meta nem a pose real para inferir suas velocidades.

As pertinências são `tri(a,b,c)` e `trap(a,b,c,d)`, nos seguintes pontos em metros:

| Entrada | Conjunto | Parâmetros |
|---|---|---|
| frontal | blocked | trap(0,12; 0,12; 0,40; 0,70) |
| frontal | clear | trap(0,50; 0,90; 3,50; 3,50) |
| lateral | close | trap(0,12; 0,12; 0,30; 0,42) |
| lateral | ideal | tri(0,30; 0,48; 0,70) |
| lateral | far | trap(0,48; 0,80; 3,50; 3,50) |

| Condição | Saída linear | Saída angular normalizada |
|---|---|---|
| frontal blocked | slow | away_fast |
| frontal clear E lateral close | medium | away_slow |
| frontal clear E lateral ideal | fast | zero |
| frontal clear E lateral far | medium | toward_slow |

As saídas lineares em m/s são slow=tri(0;0,015;0,03), medium=tri(0,02;0,045;0,07) e fast=trap(0,06;0,09;0,10;0,10). As angulares em rad/s são toward_slow=tri(−0,50;−0,30;−0,10), zero=tri(−0,10;0;0,10), away_slow=tri(0,10;0,30;0,50) e away_fast=trap(0,40;0,60;0,65;0,65). O sinal positivo normalizado significa afastar-se do obstáculo; multiplica-se pelo sentido travado (+1 esquerda, −1 direita).

O centroide usa quadratura trapezoidal da área e do primeiro momento: 201 amostras lineares em [0;0,10] e 461 angulares em [−0,50;0,65]. É uma aproximação numérica declarada, não o centroide analítico contínuo. Na grade de verificação prévia, a saída linear variou entre 0,015 e 0,085508 m/s e a angular normalizada entre −0,30 e 0,563896 rad/s. Assim, os extremos dos universos são limites, não velocidades garantidas. Todas as regras foram ativadas nos dois percursos de desvio, conforme revisão independente.

Se frontal<0,28 m, a emergência impõe v=0 e w=sentido×0,65, separadamente da inferência. Não houve ativação desse ramo nos ensaios selecionados. O logger converte valores não finitos em strings JSON estritas, e os caminhos de entrada inválida emitem parada antes de registrar os dados; este conjunto não acrescenta um teste dinâmico específico de NaN.

## Falhas e parada física

Nos testes scan_loss e odom_loss, o produtor continuou publicando e o controlador rejeitou explicitamente as mensagens depois de 3 s desde a primeira mensagem do canal. Isso simula indisponibilidade da entrada de controle; não foi um desligamento físico do sensor ou do publisher. Os dados recebidos rejeitados permanecem nos logs. Ambos já tinham percorrido aproximadamente 0,356 m quando a injeção começou.

| Falha | Limite monotônico | Última mensagem aceita → comando zero | Terminal no último /clock | Zero aplicado depois do terminal | Início da janela física estável |
|---|---:|---:|---:|---:|---:|
| scan_loss | 0,35 s | 0,359297 s | 3,34 s | +0,02 s | +0,06 s |
| odom_loss | 0,50 s | 0,519970 s | 3,56 s | +0,02 s | +0,06 s |
| short_timeout | 2 s desde primeira odom | não se aplica | 2,06 s | +0,02 s | +0,06 s |

A janela física estável tem 0,5 s com norma da velocidade XY<0,005 m/s e |velocidade yaw|<0,005 rad/s. O percurso após o último clock do terminal foi aproximadamente 0,003511 m em cada falha. Esses deltas incluem transporte/agendamento do clock e aplicação dos comandos; não representam apenas desaceleração mecânica. A injeção de odom tem header 3,08 s e último clock recebido 3,06 s, ambos preservados. O timeout curto inclui o warmup de 0,6 s, portanto o controle efetivo dura cerca de 1,4 s.

O hold terminal envia zero por 1,2 s de simulação, com limite de parede de 4 s. Todas as execuções tiveram mais de 1 s de observação após o terminal. O adaptador também dispõe de watchdog próprio de comando de 0,5 s. As evidências de parada são velocidades físicas e comandos aplicados, não apenas a publicação de um Twist zero.

## Arquivos, janelas e proveniência

- `resultados/selected_runs.json`: seis tentativas selecionadas, todas primeiras execuções.
- `attempts/<timestamp>_<cenário>/scenario.json`, `geometry.json`, `scenario.wbt`: configuração e obstáculos efetivamente usados.
- `scripts/` de cada tentativa: snapshot dos scripts executados; `execution.json`: hashes, versões, comandos, horários, PIDs e encerramento.
- `scans.jsonl`: LaserScan ROS completo, ID, recepção, aceitação e motivos; `sensor_acquisitions.jsonl`: aquisições nativas.
- `encoders_native.jsonl`, `odom.jsonl`, `truth_native.jsonl`: encoders, ROS odom e pose/velocidade/contatos físicos. Truth é avaliação, não feedback.
- `hybrid_steps.jsonl`: IDs/stamps de entradas, dt, rho/alpha, setores, corredor, modo/estado, P/I/D, pertinências, regras, áreas, momentos e saídas.
- `commands.jsonl`, `events.jsonl`: comandos publicados, transições, injeções, watchdogs e terminal; os comandos aplicados estão em truth nativa.
- `resultados/<cenário>/trajectory.csv`, `telemetry.csv`, `summary.json`: derivados portáteis para figuras e conferência.
- `resultados/provenance_checks.json`: 201 arquivos de tentativas congelados, hashes dos derivados, originais e configuração; `process_cleanup.json`: verificação dos processos.

| Cenário | Aquisições LiDAR nativas | Scans ROS recebidos | Aceitos pelo controle |
|---|---:|---:|---:|
| free | 193 | 192 | 192 |
| avoid_left | 396 | 393 | 393 |
| avoid_right | 396 | 395 | 395 |
| scan_loss | 48 | 45 | 30 |
| odom_loss | 49 | 47 | 47 |
| short_timeout | 34 | 32 | 32 |

As diferenças nativo/ROS de 1–3 scans são aquisições finais depois do fechamento do assinante, enquanto o runner ainda encerrava o produtor. A auditoria verificou ausência de lacunas internas. Cada scan usado no controle está preservado integralmente. As séries nativas de encoders/truth também podem terminar depois dos assinantes ROS; seus limites de captura permanecem explícitos.

Cada cenário usa ROS_DOMAIN_ID=201, descoberta localhost, porta Webots14921 e grupos próprios de processos. O runner encerra somente esses grupos; a checagem posterior via `ps`, sem enviar sinais adicionais, encontrou os 18 grupos registrados ausentes. Não foram encerradas outras simulações nem alterado o sistema.

## Reprodução e alcance

Para recalcular os derivados existentes no Windows, use o Python local da pasta de trabalho:

```powershell
& '.\.venv-face\Scripts\python.exe' 'output/hibrido_pid_fuzzy_turtlebot3_2026-10-18/scripts/summarize_hybrid.py'
```

Para uma nova simulação, primeiro copie esta prática para uma nova pasta de saída, preservando o arquivo histórico. No WSL com ROS Jazzy carregado, execute `python3 <nova_pasta>/scripts/run_hybrid.py --scenario all`; cada cenário também pode ser selecionado pelo nome em `--scenario`. O runner usa apenas assets locais e escreve novo protocolo, snapshots e tentativas. O verificador de limpeza/proveniência deve ser executado no WSL após o término. Não execute novamente na pasta congelada, pois protocolo e seleção são atualizados pelo runner.

Esta evidência demonstra o híbrido em dois arranjos estáticos conhecidos e uma referência livre, com falhas de entrada controladas. Não estabelece estabilidade global, ótimo de trajetória, superioridade estatística, comportamento em multidões, obstáculos móveis, superfícies que o LiDAR não vê ou garantia contra todas as colisões. O corredor pode deixar de oferecer saída quando a meta está fora do alcance; não há planejador global. Não foram usados SLAM, Nav2, mapa prévio para decisões, poses impostas nem navegação física real. Os arquivos de Obsidian e MestradoPUC são atualizados separadamente pelo integrador, a partir desta evidência congelada.
