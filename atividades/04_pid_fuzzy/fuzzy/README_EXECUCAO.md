# A05-2 — Controle Fuzzy de posição no TurtleBot3 Burger

Em 18/10/2026 foram executados **seis ensaios reais de simulação**, com o TurtleBot3 Burger oficial no Webots R2025a. Os três alvos nominais foram alcançados com erro físico final de **2,80 cm, 2,84 cm e 2,83 cm**. Perda de odometria, timeout e uma entrada NaN controlada provocaram parada, com imobilidade física verificada posteriormente. Todos os casos concluíram na primeira tentativa, sem mudanças de regras após o início dos testes.

Esta prática cobre o item 2 de SRI5, página 19: repetir a navegação até uma posição desejada usando Fuzzy. As páginas 12–17 fundamentam fuzzificação, regras e defuzzificação; a página 18 propõe uma demonstração em MATLAB. A execução presente é Python/ROS 2 no TurtleBot3 e não reproduz essa demonstração MATLAB. Fuzzy híbrido com desvio de obstáculos permanece fora deste exercício.

## Adaptação dos exemplos da aula

Foram lidos `Fuzzy_linear.py`, `Fuzzy_angular.py` e `Fuzzy_turtlebot.py`. O último opera no turtlesim com P linear e Fuzzy angular. Aqui os **dois canais são Fuzzy**, com sistemas Mamdani SISO: distância → velocidade linear e erro de rumo → velocidade angular. Não há P, I, D ou fallback proporcional no cálculo das velocidades.

As regras, conjuntos e parâmetros abaixo são escolhas locais registradas antes dos ensaios em `resultados/predeclared_protocol.json`. Não são apresentados como parâmetros prescritos pelo professor. O cálculo de α usa rumo desejado menos rumo atual; portanto α positivo exige giro positivo em ROS. Isso coincide com o código angular fornecido, mas diverge da regra ilustrativa de sinal oposto escrita na página 16. A divergência foi explicitada e a coerência de sinais foi verificada antes da coleta.

## Sistemas de inferência declarados

Na notação abaixo, `tri(a,b,c)` é triangular e `trap(a,b,c,d)` é trapezoidal, com ombros permitidos quando os extremos coincidem. Pertinência máxima é 1. Os universos são distância 0–4 m, rumo −π–π rad, velocidade linear 0–0,15 m/s e velocidade angular −0,8–0,8 rad/s.

| Canal linear: entrada | Pertinência de distância | Regra e saída |
|---|---|---|
| very_near | trap(0; 0; 0,03; 0,10) | slow: tri(0; 0,02; 0,04) m/s |
| near | tri(0,03; 0,15; 0,35) | medium: tri(0,03; 0,065; 0,10) m/s |
| far | trap(0,15; 0,50; 4; 4) | fast: trap(0,09; 0,15; 0,15; 0,15) m/s |

| Canal angular: entrada | Pertinência de rumo | Regra e saída |
|---|---|---|
| negative_big | trap(−π; −π; −0,6; −0,15) | negative_fast: trap(−0,8; −0,8; −0,65; −0,4) rad/s |
| negative | tri(−0,6; −0,15; 0) | negative_slow: tri(−0,5; −0,25; 0) rad/s |
| zero | tri(−0,15; 0; 0,15) | zero: tri(−0,08; 0; 0,08) rad/s |
| positive | tri(0; 0,15; 0,6) | positive_slow: tri(0; 0,25; 0,5) rad/s |
| positive_big | trap(0,15; 0,6; π; π) | positive_fast: trap(0,4; 0,65; 0,8; 0,8) rad/s |

Cada linha é uma regra “SE entrada pertence ao conjunto, ENTÃO saída pertence ao conjunto indicado”. A ativação é o grau de pertinência de entrada; a implicação recorta a saída pelo mínimo; a agregação das regras toma o máximo. Entradas fora do universo são limitadas e o fato é registrado. Uma área agregada nula provoca erro e parada; não existe troca silenciosa para outro controlador.

A defuzzificação calcula momento dividido pela área agregada. São usadas quadraturas trapezoidais sobre **301 pontos lineares**, espaçados em 0,0005 m/s, e **401 pontos angulares**, espaçados em 0,004 rad/s. Essa é uma aproximação numérica do centroide contínuo, inclusive ao integrar `x × pertinência`; não se afirma integração analítica exata dos segmentos.

As saídas efetivas dependem dessas formas de pertinência. Na verificação prévia do universo, o canal linear produziu aproximadamente 0,020–0,1300014 m/s e o angular até ±0,6530401 rad/s. Os valores 0,15 e 0,8 são limites permitidos, não velocidades que o centroide necessariamente alcança. Esse detalhe deve ser considerado ao comparar o tempo de chegada com o PID.

O canal linear isolado gera cerca de 0,02 m/s mesmo em distância zero. O estado de chegada, verificado antes da inferência, prevalece e publica zero dentro da tolerância. Os sete testes prévios de cobertura, sinais, limites, saída angular em zero e monotonicidade linear na grade passaram; constam em `resultados/inference_contract_checks.json`. Eles não constituem uma prova de estabilidade global.

## Controle, relógios e condições iguais às do PID

O erro de distância é `ρ = hypot(x* − x, y* − y)`. O rumo é `α = wrap(atan2(y* − y, x* − x) − yaw)`, normalizado por `atan2(sin α, cos α)`. O giro recebe prioridade quando `|α| > 0,55 rad`, forçando velocidade linear zero. O avanço é liberado novamente quando `|α| < 0,20 rad`. O gate é separado da inferência, que registra sua saída antes e depois dessa restrição.

Foram mantidos os mesmos alvos, modelo, mundo livre, calibração, seed 199, limites e critérios da prática PID:

- Metas em odom: (1,2; 0), (1,2; 1,0) e (−0,8; −0,6) m.
- Warmup de 0,6 s; chegada em `ρ ≤ 0,035 m`, sustentada por pelo menos 0,5 s; hold terminal de zero por 1,2 s.
- Diagnóstico físico prévio de erro ≤0,08 m nas chegadas.
- Limite de 45 s simulado nos casos normais e guarda de parede de 85 s.
- Watchdogs de idade da odometria de 0,5 s por monotônico e por tempo simulado; zero sem estado inicial, em timeout ou estado obsoleto.
- Velocidades físicas finais XY e yaw inferiores a 0,005 m/s e 0,005 rad/s na janela final de meio segundo.

O timer de controle é de parede, com período de 20 ms. O controlador processa cada novo timestamp de odometria uma vez; registra dt e `dt_origin_stamp_ns` para verificar a sequência, embora Fuzzy não acumule integral nem derive erro. Nos intervalos sem atualização, republica o último comando sem recalcular a inferência. O primeiro dt vem do último stamp observado no warmup.

Odometry, TF e `/clock` recebem timestamps do Webots. O monotônico é usado para latência e watchdog de recepção. O evento registra o relógio disparador. O último `/clock` recebido pode atrasar em relação ao header da odometria no mesmo callback: ambos os valores são preservados, sem tratar o callback como sincronização perfeita.

## Modelo, odometria e avaliação

O Burger oficial R2025a e seus assets foram copiados para a nova pasta; os originais e a prática PID anterior foram preservados. `assets/manifest.json` contém URLs e hashes; as fontes `.source` também estão disponíveis. O mundo possui chão de 14 × 14 m, sem obstáculos, e passo físico de 20 ms. O LiDAR físico continua montado, mas sua aquisição e publicação estão desativadas. Não há imposição de poses durante os ensaios.

A odometria usa apenas os encoders das rodas, raio 0,033 m e integração diferencial por arco exato. A separação nominal é 0,160 m; a separação efetiva para odometria é 0,17792 m, derivada do multiplicador oficial 1,112 do YAML preservado. Esse parâmetro é o mesmo do PID e não foi ajustado às trajetórias Fuzzy.

O frame odom começa no primeiro par finito de encoders. A truth do simulador é alinhada por posição XY e yaw iniciais exclusivamente para avaliação de erro, percurso e parada. Ela não corrige nem substitui o feedback. As covariâncias de Odometry são placeholders zero, sem estimação de incerteza. A maior velocidade comandada a uma roda nesta coleta foi 4,64754 rad/s, abaixo do limite oficial de 6,67 rad/s.

## Resultados e paradas

| Caso | Terminal | Erro final odom | Erro físico final | Percurso físico | Último clock recebido no terminal |
|---|---|---:|---:|---:|---:|
| straight | ARRIVED | 0,02827 m | 0,02799 m | 1,17201 m | 12,22 s |
| diagonal | ARRIVED | 0,02898 m | 0,02837 m | 1,53413 m | 16,22 s |
| behind | ARRIVED | 0,02901 m | 0,02833 m | 0,97219 m | 15,02 s |
| odom_loss | ODOM_STALE | 0,82572 m | 0,82565 m | 0,37435 m | 3,56 s |
| short_timeout | TIMEOUT | 2,81804 m | 2,81805 m | 0,18195 m | 2,10 s |
| nan_input — teste separado | INVALID_ODOM | 0,89328 m | 0,89325 m | 0,30675 m | 3,10 s |

Os três últimos casos foram interrompidos deliberadamente antes da meta. Nas chegadas, o assentamento observado foi 0,50 s, 0,52 s e 0,50 s; a diferença de 20 ms decorre da discretização e do agendamento. O caso traseiro começou em giro com velocidade linear zero. As trajetórias foram produzidas por movimento físico simulado, não por teletransporte ou lista programada de poses.

Em `odom_loss`, o primeiro header rejeitado tem stamp 3,08 s; o último `/clock` recebido no evento ainda era 3,06 s. A última entrada aceita também tinha stamp 3,06 s. O watchdog monotônico disparou com idade de 0,51956 s, e o primeiro comando zero ocorreu **0,52041 s após a recepção da última entrada aceita**. O publisher permaneceu ativo: a falha foi uma rejeição intencional no consumidor, explicitamente registrada. O robô já havia se deslocado mais de 0,28 m antes da injeção.

O caso `nan_input` foi acrescentado apenas como regressão de segurança e fica fora dos cinco pares Fuzzy/PID. Foi injetado um único NaN na cópia local de x destinada ao controle, depois de 3 s e de mais de 0,28 m percorridos. A mensagem ROS original permaneceu finita e foi preservada. A validação provocou `INVALID_ODOM` e publicou zero antes de registrar a entrada inválida. O logger serializa não finitos como strings JSON (`"NaN"`, `"Infinity"`, `"-Infinity"`), mantendo JSON estrito e evitando a exceção identificada no caminho do logger anterior. O primeiro zero foi registrado **3,14 ms após o evento de injeção**; não houve inferência sobre essa amostra nem encerramento anormal do logger.

Essas latências dizem respeito ao comando publicado, não à imobilidade instantânea do robô. Todos os ensaios continuaram observando a física por mais de 1 s após o terminal. A maior velocidade XY na última janela de meio segundo foi inferior a 9,2 × 10⁻⁷ m/s; a maior velocidade de yaw foi inferior a 6,2 × 10⁻¹⁰ rad/s. Transporte, agendamento e desaceleração são analisados separadamente pela auditoria.

## Comparação com o PID e alcance da conclusão

Os cinco cenários comuns permitem comparar esta configuração Fuzzy com a configuração PID previamente executada, usando os mesmos alvos e critérios. O sexto caso NaN não participa dessa comparação. Os dados PID originais não foram alterados; o revisor preserva cópias do baseline e calcula a comparação a partir dos dados brutos.

O Fuzzy escolhido tem máximo efetivo de avanço próximo de 0,13 m/s, enquanto o PID pode comandar 0,15 m/s; também existem diferenças na resposta angular. Portanto, uma diferença de duração neste experimento não demonstra superioridade geral de um algoritmo sobre o outro. Os testes usam um mundo livre, uma única configuração de regras e uma execução por caso. Não avaliam obstáculos, ruído, variação de atrito, cargas, alvos móveis, sintonia ótima ou generalização estatística.

## Arquivos, proveniência e reprodução

`resultados/selected_runs.json` aponta as seis tentativas definitivas: `20261018T224904Z_straight`, `224923Z_diagonal`, `224945Z_behind`, `225006Z_odom_loss`, `225015Z_short_timeout` e `225022Z_nan_input`, todas sob `attempts/` com prefixo de data completo.

Cada tentativa preserva mundo, URDF, regras/pertinências, snapshots dos scripts, comandos de lançamento, versões e logs completos. Os arquivos `fuzzy_steps.jsonl` registram entrada, pertinências, ativações, área, momento, saída defuzzificada, gate e comando. `odom.jsonl` preserva as mensagens originais, a cópia usada pelo controle e aceitação/rejeição. Encoders e truth nativos, TF, clock, eventos e comandos também são mantidos.

`resultados/<caso>/trajectory.csv` contém todos os passos nativos; `telemetry.csv` contém cada atualização Fuzzy com os mesmos campos comuns de trajetória/erro/comando usados no PID e colunas adicionais de inferência. `resultados/summary.json` reúne métricas e **78 verificações do executor**, todas aprovadas. As sete verificações prévias de inferência constam em arquivo separado.

`resultados/provenance_checks.json` registra **43 verificações**, todas aprovadas, e hashes dos **202 arquivos das execuções**. Confirma protocolo anterior à coleta, as mesmas funções executadas em todos os casos, assets/calibração preservados e fontes PID anteriores intactas. `resultados/process_cleanup.json` confirma ausência dos 18 grupos próprios após o encerramento. A auditoria independente e a comparação com PID são fornecidas nos arquivos produzidos pelo revisor nesta pasta.

O ambiente é Ubuntu 24.04.5 LTS no WSL, ROS Jazzy e Webots R2025a, com os pacotes já instalados `webots_ros2_driver` e `webots_ros2_turtlebot` 2025.0.0, `rclpy` 7.1.12 e `tf2_ros` 0.36.23. A inferência usa apenas a biblioteca padrão do Python; nenhuma dependência foi instalada. O domínio ROS é 200, a descoberta é localhost, os tópicos usam `/mestrado_fuzzy/` e a porta Webots é 14920. A limpeza enviou sinais somente aos grupos criados pelo runner.

Para recalcular sem simular: `python scripts/summarize_fuzzy.py`, `python scripts/check_fuzzy_contract.py` e, no WSL para conferir processos, `python scripts/verify_fuzzy_artifacts.py`. Para um novo ensaio intencional, carregue `/opt/ros/jazzy/setup.bash` e execute `python3 scripts/run_fuzzy.py --scenario all` ou selecione um caso. O runner preserva tentativas anteriores e cria novas subpastas. `prepare_practice.py` foi um bootstrap único de desenvolvimento e agora recusa sobrescrever os fontes Fuzzy corrigidos; não deve ser usado para reprodução.

Esta etapa mantém os arquivos na pasta da prática. A integração ao Obsidian e à pasta MestradoPUC é realizada separadamente pelo integrador do projeto.
