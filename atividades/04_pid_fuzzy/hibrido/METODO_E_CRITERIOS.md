# A05-3 — PID para posição e Fuzzy para desvio por LiDAR

Método iniciado em 18/10/2026, antes dos ensaios desta prática. O **item 3 da [página 19 de SRI5](fontes/SRI5-pagina-019.png)** pede combinar PID para controle de posição com Fuzzy para desvio de obstáculos, alternando entre os dois conforme a distância identificada pelo LiDAR. O controle deve alcançar uma posição e demonstrar desvio causado por leituras reais do sensor simulado. Uma curva desenhada, uma sequência fixa de poses ou apenas alternar nomes de estados não satisfaz essa combinação.

Os fundamentos preservados são a [equação PID da página 7](fontes/SRI5-pagina-007.png), [distância e erro angular da página 12](fontes/SRI5-pagina-012.png), [etapas Fuzzy da página 14](fontes/SRI5-pagina-014.png), [regras da página 16](fontes/SRI5-pagina-016.png) e [centroide da página 17](fontes/SRI5-pagina-017.png). Os arquivos TXT/PNG foram copiados sem alteração. O enunciado não fornece ganhos, funções de pertinência, metas, limiares ou cenários; essas são escolhas documentadas da implementação. Esta prática não executa a demonstração MATLAB da página 18.

## Papéis dos controladores e sinal

No modo de posição, calcular `ρ=hypot(gx−x,gy−y)` e `α=wrap(atan2(gy−y,gx−x)−yaw)` com pose estimada por encoders. O PID deve preservar termos P, I e D não nulos, tempo medido, filtro de derivada, limites e anti-windup explícitos. Durante desvio, a parte integral deve ser congelada ou reinicializada de maneira declarada, evitando acumular erro de alvo enquanto o PID não controla o movimento. Não reutilizar derivadas antigas após uma troca de modo sem tratar o salto.

No modo de desvio, os antecedentes Fuzzy vêm dos setores do LiDAR e do estado interno permitido. Declarar as funções de pertinência, a tabela de regras, operadores de inferência e defuzzificação. Uma regra pode incorporar persistência do lado escolhido para evitar oscilação, mas a direção/velocidade de desvio deve continuar dependente da percepção. Registrar a inferência completa e qualquer saturação ou gate aplicado depois.

Para a convenção ROS de x para frente, y para esquerda e z para cima, yaw/velocidade angular positiva gira anti-horário. Com erro desejado−atual, `α>0` pede giro positivo. A regra de sinal contrário no exemplo da página 16 diverge dessa convenção e do código angular fornecido; esta prática usará sinais consistentes, mantendo a fonte original. [REP-103](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0103.rst).

As transições devem usar distâncias observadas, histerese e condições explícitas. Registrar por transição a leitura, o limiar, o estado anterior/novo e o comando. O critério de retornar ao PID deve impedir trocas rápidas enquanto o obstáculo permanece próximo; retenção temporária ou memória de direção precisam ser visíveis nos registros. Estar fora do setor frontal não prova que a lateral da carroceria já ultrapassou o obstáculo.

## Robô, estimativa e percepção

Usar o TurtleBot3 Burger oficial no Webots, ROS 2 Jazzy e movimento pelos atuadores. Odom deve vir dos encoders de roda, sem corrigir a estimativa com a pose exata. A origem é o primeiro par válido de encoders. O modelo anterior usa raio `0,033 m`, separação nominal `0,16 m` e multiplicador de odometria `1,112`, obtidos no [YAML oficial Webots ROS 2 2025.0.0](https://raw.githubusercontent.com/cyberbotics/webots_ros2/2025.0.0/webots_ros2_turtlebot/resource/ros2control.yml); a auditoria conferirá cópia, hash e valores efetivos.

Truth, geometria de obstáculos e contatos do Supervisor são dados de avaliação. Eles não devem fornecer ao controlador uma rota, antecipar obstáculos nem comandar teletransporte. O alvo XY é conhecido pelo PID; isso não equivale a conhecer a localização dos obstáculos. Não se exige orientação final se ela não fizer parte do protocolo.

Cada scan deve preservar frame, carimbo, limites, incremento e vetor integral de distâncias. Calcular `θ_i=angle_min+i·angle_increment`, incluindo incremento negativo quando informado. Os setores são definidos por ângulo no frame do sensor, não por índices presumidos. O [LaserScan Jazzy](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/LaserScan.msg) define ângulo zero à frente e positivo em torno de +z, e solicita descartar valores fora de `[range_min,range_max]`.

Aceitar distâncias finitas dentro dos limites inclusivos. NaN, −Inf e valores finitos fora da faixa não devem ser convertidos em espaço livre. Para este sensor Webots, +Inf pode representar ausência de retorno até o alcance máximo; essa interpretação deve aparecer separadamente de um scan ausente ou setor inválido. Não criar pontos artificiais e chamá-los de medidas. Conferir contagens por setor, significado de mínimo/percentil adotado e resposta a setor sem informações válidas.

O sensor Burger anterior tem extrínseca `(-0,03;0;0,173) m` e usa um snapshot fixed, com `time_increment=0`. Os centros angulares do motor Webots são `θ_0=FOV/2−FOV/(2N)` e `Δθ=−FOV/N`, conforme [WbLidar.cpp R2025a](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/src/webots/nodes/WbLidar.cpp). Não transferir configuração automaticamente: conferir a instância executada. `getRangeImage` devolve a última imagem; publicar somente a cada aquisição real programada evita contar a mesma leitura como nova. Ruído e período devem ser registrados.

## Tempo, limites e falhas

Guardar os stamps de odometria e scan efetivamente usados em cada decisão, sem confundir último `/clock` recebido com o tempo exato do callback. Dinâmica e idade simulada usam a mesma base simulada; watchdog de parede usa monotônico e permanece ativo mesmo sem callback do sensor. Declarar os timeouts e o relógio que disparou. A mensagem [Odometry](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/nav_msgs/msg/Odometry.msg) expressa pose no frame pai e velocidade no filho.

Movimento exige odometria e percepção válidas. Falta de um deles deve comandar parada, inclusive enquanto o outro permanece ativo. Testes dirigidos de perda de LiDAR e de odometria devem preservar os registros e a posição observada, para verificar o que aconteceu depois da ordem. Não é necessário ampliar a bateria para toda falha concebível; listar exatamente as falhas exercitadas.

Os limites combinados de v e ω devem respeitar cada roda: `ω_roda=(v±L·ω/2)/r`. Comparar comandos e velocidades aplicadas com o `maxVelocity` do modelo. Término por chegada/falha/timeout deve manter zero e registrar a desaceleração. Publicação de zero, aplicação no driver e imobilidade física são eventos diferentes; medir intervalos usando bases temporais compatíveis. O tempo medido desde o último `/clock` no terminal pode incluir transporte/agendamento e não é uma latência mecânica pura.

## Corpo, distância e contato

Range do LiDAR é distância ao sensor, não folga do corpo. A [derivação geométrica anterior preservada](fontes/GEOMETRIA_BURGER_REFERENCIA.json) calcula limites das caixas do chassi, rodas, apoio, sensor e parafusos a partir de `boundingObject` dos PROTOs oficiais. Ela só pode ser reutilizada se os hashes/instâncias coincidirem. O maior limite radial vertical anterior é `0,114205263 m`; um círculo de raio `0,12 m` pode conter o robô vertical, mas a inclinação observada precisa ser considerada.

Para esses mesmos componentes, o limite conservador `0,114206 + 0,21·sin(tilt_max)` inclui o deslocamento radial causado pela inclinação até a altura envolvente de 0,21 m. Verificar esse limite contra o raio adotado e registrar tilt máximo; se ultrapassar o raio, recalcular a envoltória em vez de manter uma garantia inválida. As malhas visuais não substituem os volumes de colisão. [PROTO oficial Burger](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/robotis/turtlebot/protos/TurtleBot3Burger.proto).

Com obstáculos alinhados aos eixos e dimensões conhecidas, calcular distância assinada do centro da base ao contorno XY e subtrair o raio conservador. Folga positiva demonstra separação nas poses amostradas; folga negativa do círculo não prova colisão do corpo exato. A trajetória entre amostras e o comportamento em hardware não são garantidos por essa métrica. Relatar frequência e maior deslocamento entre amostras.

Preservar todos os pontos de contato e associá-los às caixas dos obstáculos, distinguindo contatos esperados no piso. Um contador baseado apenas em altura não é suficiente como prova geral. Conferir que a observação de contatos esteve ativa. O [Supervisor Webots R2025a](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/docs/reference/supervisor.md) fornece pose e contatos para avaliação independente.

## Critérios de avaliação

O protocolo numérico será congelado antes dos ensaios finais. Deve incluir chegada com tolerância sustentada e parada física, ao menos um caso com obstáculo que exija `PID→Fuzzy→PID`, folga observada e ausência de contatos com obstáculos. O caso livre, se executado, verifica que o modo de desvio não é acionado artificialmente; sua comparação é apenas descritiva. Caso de desvio precisa mostrar avanço após contornar, não apenas giro ou parada indefinida.

### Plano inicial revisado antes das execuções

O executor propôs alvo `(2,4;0) m`, três casos de navegação (livre, caixa com barreira à direita, geometria espelhada) e perda de scan, perda de odometria e timeout. A configuração definitiva de entrada `PID→AVOID` foi refinada antes dos ensaios: mínimo frontal `<0,65 m` **e corredor bloqueado**, ou emergência frontal `<0,28 m`. O retorno exige frontal `>0,85 m`, corredor percebido para o alvo livre por `0,4 s` e pelo menos `0,6 s` em desvio. Setor frontal: `[-25°;25°]`; laterais: `[60°;120°]` e `[-120°;−60°]`.

Na entrada do desvio, escolher o lado com maior abertura lateral e manter esse sentido durante o mesmo episódio. Para seguir o obstáculo do lado oposto ao giro inicial, a inferência angular normalizada propõe: frente bloqueada → afastamento rápido; frente livre e lateral próxima → afastamento lento; frente livre e lateral ideal → giro zero; frente livre e lateral distante → aproximação lenta. O sinal relativo será multiplicado pelo sentido travado; “aproximação” inverte esse sinal. A velocidade linear será Fuzzy a partir da frente, limitada a `0,10 m/s`. Frontal `<0,28 m` impõe emergência com v zero e giro no sentido escolhido; esse override é registrado separadamente.

O corredor é calculado com os pontos LiDAR em `base_link`: `x=r cosθ−0,03`, `y=r sinθ`; projeção ao longo da direção `α` e transversal a ela. Um ponto com `0<along<ρ` e `|lateral|<0,20 m` bloqueia o corredor. Essa condição usa percepção e alvo, sem ler a geometria verdadeira. Um resultado livre só descreve a parte observável: não certifica o trecho além do alcance, oclusões ou ausência de retorno físico. Os índices bloqueadores e o alcance observado devem constar nos registros. A configuração numérica definitiva ficará no protocolo e nos snapshots executados; mudanças anteriores aos ensaios precisam ser indicadas.

A auditoria recalculará os setores a partir de scans completos, as razões de troca e cada saída do controlador ativo. Conferirá que alterações de distância realmente ativam regras e mudam comandos, e que o PID retoma a aproximação ao alvo. Os dados utilizados precisam preceder ou coincidir com a decisão, com idades compatíveis. Reintegrar encoders e avaliar a pose verdadeira separadamente, com tolerância aritmética de `1e−9` para os mesmos dados; erro de quadratura Fuzzy será distinguido dessa tolerância.

Guardar seleção final e todas as tentativas, incluindo eventuais testes de desenvolvimento. Não substituir ou excluir uma tentativa malsucedida sem explicação. O parecer será limitado aos cenários executados: sem afirmação de planejamento global, solução de becos sem saída, robustez universal, superioridade sobre PID/Fuzzy isolados ou certificação de segurança física.

## Configuração congelada e alcance dos critérios

O [protocolo prévio](resultados/predeclared_protocol.json) fixa chegada XY com ρ≤0,035 m por 0,5 s, erro físico diagnóstico ≤0,08 m, hold terminal de 1,2 s, folga diagnóstica mínima de 0,03 m além do círculo de 0,12 m. Parada física é avaliada na janela final de 0,5 s por norma XY da velocidade e |ωz| inferiores a 0,005 m/s e 0,005 rad/s. Tais limites são escolhas da prática, não exigências do professor nem normas de segurança. As metas não prescrevem orientação final.

Os PID usam (Kp,Ki,Kd)=(0,8;0,03;0,08) linear e (2,2;0,05;0,15) angular, filtro de derivada τ=0,12 s, integral limitada a ±1, anti-windup condicional e v∈[0;0,15], ω∈[−0,8;0,8]. O giro prioritário entra com |α|>0,55 rad e libera abaixo de 0,20 rad. Ambos os estados PID são reinicializados em cada troca de modo.

O Fuzzy de desvio é Mamdani de duas entradas (frente e lateral do obstáculo), AND=min, implicação=min, agregação=max. Frente tem termos blocked/clear; lateral, close/ideal/far. As quatro regras por canal e todos os vértices estão no protocolo. O centroide é aproximado por quadratura trapezoidal de μ e xμ: 201 pontos em [0;0,10] m/s e 461 em [−0,50;0,65] rad/s relativos ao lado do obstáculo. Isso difere da integração analítica por segmentos do [centroide de referência scikit-fuzzy](https://raw.githubusercontent.com/scikit-fuzzy/scikit-fuzzy/master/skfuzzy/defuzzify/defuzz.py). Não se requer simetria ímpar nessa variável relativa: o sinal físico é a saída multiplicada pelo sentido travado ±1.

Watchdogs prévios: odometria 0,5 s e scan 0,35 s, em relógio monotônico e simulado; timeout de navegação 90 s e teste de timeout em 2 s. A perda será injetada descartando mensagens no controlador, preservando a publicação e o raw recebido. Não equivale a testar todas as falhas de transporte.

O corredor usa o scan recente no frame da base na aquisição junto da direção do alvo na odometria atual; não há compensação do pequeno movimento entre esses stamps. A auditoria medirá a idade observada e registrará essa aproximação reativa. O driver recebe comandos com profundidade 1, evitando manter uma fila de comandos antigos; ainda assim, a chegada do zero e a imobilidade serão observadas separadamente.
