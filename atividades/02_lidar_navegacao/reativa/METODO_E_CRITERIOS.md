# A03-2 — método e critérios de avaliação

Revisão metodológica independente, iniciada em 18/10/2026. Este arquivo define o que conferir; não declara a atividade aprovada antes dos ensaios. Parâmetros e limiares numéricos de controle serão escolhas explícitas da implementação, não requisitos atribuídos ao professor.

## Enunciado e simulador

A [página 40 de SRI03](fontes/SRI03-pagina-040.txt) pede que o TurtleBot navegue com uma velocidade fixa definida e desvie dos obstáculos conforme as leituras do LiDAR. A [página 11](fontes/SRI03-pagina-011.txt) permite utilizar outros simuladores além do Gazebo.

Esta prática usará o **TurtleBot3 Burger oficial disponível no Webots local**, com a interface ROS 2 instalada. A prática anterior, A03-1, usou um sensor estático no Gazebo; seus resultados não comprovam movimento ou desvio nesta prática. Identificar versões, mundo, modelo e alterações locais nos registros. O [pacote oficial webots_ros2_turtlebot](https://raw.githubusercontent.com/cyberbotics/webots_ros2/master/webots_ros2_turtlebot/README.md) descreve sua finalidade de integração ROS 2 para o Burger simulado.

## Interpretação da velocidade fixa

Adotar um único comando linear nominal positivo `v_nominal` durante os estados de avanço. Paradas, emergência e giros de reposicionamento podem usar `v=0`, desde que isso seja declarado. Essa é a interpretação operacional adotada para a atividade; não se afirma velocidade translacional positiva constante durante todo o ensaio.

Registrar a velocidade nominal, os estados, os comandos efetivamente publicados e a velocidade observada. Dinâmica, discretização e aceleração fazem a velocidade medida diferir do comando; não confundir a constância do setpoint com igualdade instantânea da velocidade física. Definir limites angulares e respeitar os motores. A referência de hardware publicada pela ROBOTIS informa máximo de 0,22 m/s para o Burger; o modelo simulado e seus parâmetros locais devem ser identificados separadamente. [Especificações oficiais](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/#specifications).

## Reatividade verificável

O controlador deve escolher avanço, giro ou parada a partir dos dados atuais de LiDAR e de estados internos declarados. A sequência de manobras não deve ser um roteiro de poses, tempos ou coordenadas de obstáculos. Pose e geometria do mundo podem ser usadas por um observador para medir o resultado; não devem fornecer antecipadamente o trajeto ao controlador reativo.

Guardar, por decisão: instante de recepção e carimbo do scan, idade do dado, estatísticas dos setores, condição de transição, estado anterior/novo e comando. Salvar scans completos relevantes para recalcular os setores. Uma simples trajetória curva não comprova que o LiDAR causou o desvio; deve haver correspondência entre detecção, condição de controle, comando e mudança de rumo.

O ensaio deve demonstrar avanço, aproximação de ao menos um obstáculo, mudança de rumo antes de contato e retomada do avanço. Um robô que apenas gira continuamente ou permanece parado não satisfaz a navegação. Registrar distância percorrida e proporção de tempo por estado. Repetir em condições de partida ou geometria distintas aumenta a evidência; resultados valem apenas para os cenários realmente executados.

## Ângulos, leituras e QoS

Calcular os ângulos como `theta_i = angle_min + i * angle_increment`, mantendo índices originais. Definir os setores em ângulo, e não por posições presumidas no vetor. Preservar frame e offsets do sensor. Descartar NaN, infinitos negativos e distâncias finitas fora dos limites declarados; ausência de leituras confiáveis em um setor necessário não deve ser tratada silenciosamente como passagem livre. Infinito positivo pode representar ausência de retorno até o alcance no simulador, mas essa interpretação precisa ser confirmada para o driver e distinguida de sensor indisponível. [LaserScan oficial Jazzy](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/LaserScan.msg).

O driver Webots ROS 2 versão 2025.0.0 publica `angle_min` positivo, `angle_max` negativo e **incremento angular negativo**. Seu publisher de LaserScan usa `SensorDataQoS().reliable()`. Conferir os valores da versão local e a orientação frontal com uma geometria conhecida; não reutilizar a ordem do scan anterior do Gazebo. [Código oficial do driver](https://raw.githubusercontent.com/cyberbotics/webots_ros2/2025.0.0/webots_ros2_driver/src/plugins/static/Ros2Lidar.cpp).

O perfil ROS 2 Jazzy `sensor_data` usa KEEP_LAST, profundidade 5, BEST_EFFORT e VOLATILE. Registrar o QoS dos endpoints efetivos, confirmar comunicação e evitar fila grande de scans antigos. [Definição oficial RMW](https://raw.githubusercontent.com/ros2/rmw/jazzy/rmw/include/rmw/qos_profiles.h). QoS compatível não substitui verificação de atualização dos dados.

## Segurança e perda de dados

Só liberar avanço após receber dados válidos. Um watchdog deve continuar funcionando quando nenhum callback de scan chega. Usar relógio monotônico para falta de mensagens e registrar separadamente o tempo simulado, evitando depender de um relógio de simulação pausado para detectar silêncio. A idade aceitável, o período de controle e o tempo de parada precisam ser definidos e medidos.

Testar ao menos ausência inicial de scan e interrupção após movimento. Interromper somente a entrada do controlador, preservando a observação do robô, permite verificar a parada. Publicar zero não comprova imobilidade: conferir a trajetória/velocidade depois. Parada por timeout e encerramento devem emitir comandos de parada e aguardar a confirmação observável. Se o processo controlador morrer, um watchdog apenas dentro dele deixa de atuar; não alegar cobertura dessa falha sem mecanismo independente e ensaio correspondente.

## Footprint e colisão

Distância medida a partir do LiDAR não é a folga entre a carroceria e o obstáculo. O PROTO oficial posiciona o LiDAR em um slot deslocado para trás da origem do robô e inclui colisões do chassis, rodas e apoio. A origem do eixo das rodas, o footprint e a pose do sensor precisam ser documentados com base no modelo realmente executado. [TurtleBot3Burger.proto R2025a](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/robotis/turtlebot/protos/TurtleBot3Burger.proto).

Pode-se usar uma região circular conservadora que contenha a projeção das colisões no plano; o raio deve ser justificado. Na auditoria, calcular a distância do centro dessa região às superfícies dos obstáculos e subtrair o raio. Para círculo conservador, folga positiva comprova separação geométrica nas poses amostradas; folga negativa não prova contato da carroceria exata. Considerar também o volume varrido durante giros e o deslocamento entre amostras.

Registrar os contatos físicos informados pelo simulador, distinguindo contato esperado das rodas/apoio com o chão de contato com obstáculos. Um contador sem mensagens não demonstra ausência de colisões: a observação deve estar ativa e ter escopo conhecido. O [Supervisor oficial do Webots](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/docs/reference/supervisor.md) permite observar pose, evolução do mundo e contatos; essas observações devem permanecer separadas das decisões reativas.

### Derivação a partir dos assets locais

Os arquivos locais Burger, LDS-01 e CapScrew foram inspecionados. Seus hashes e as fórmulas estão em [GEOMETRIA_BURGER.json](GEOMETRIA_BURGER.json). O envelope considera as primitivas de `boundingObject`; as malhas de aparência não definem a colisão física.

| Componente | Limite superior da distância radial à origem da base |
|---|---:|
| Primeira caixa do chassis | 0,105700 m |
| Segunda caixa do chassis | 0,110257 m |
| Rodas, limite conservador independente da orientação do cilindro | 0,114205 m |
| Apoio esférico | 0,085000 m |
| Caixa da base do LiDAR, limite conservador | 0,077237 m |
| Cilindro do LiDAR, limite conservador | 0,063679 m |
| Parafusos do LiDAR, limite conservador | 0,047921 m |

Um círculo de **raio 0,12 m**, centrado na origem do `Robot`, contém essas projeções para o robô na postura vertical. O limite mais conservador acima deixa aproximadamente 5,8 mm até esse raio. Para as caixas do chassis, calcula-se a distância ao canto XY mais afastado; para as primitivas rotacionadas, a soma da distância do centro ao raio de uma esfera envolvente fornece um limite superior. Essas aproximações são deliberadamente conservadoras.

A origem da medição LiDAR exige somar duas translações: slot do Burger `(-0,03; 0; 0,153)` mais translação padrão do LDS-01 `(0; 0; 0,02)`, resultando em **`(-0,03; 0; 0,173) m`**. Com yaw do sensor zero, um retorno corresponde a `x_base=-0,03+r*cos(theta)` e `y_base=r*sin(theta)`. O valor 0,153 m é a altura do slot, não a altura final do sensor.

O LDS-01 local tem alcance padrão 0,12–3,5 m, 360 raios, FOV de 6,28318 rad e parâmetro `noise=0,0043`. O mundo pode sobrescrever alguns desses campos; registrar os valores efetivamente usados, sem presumir ausência de ruído a partir da prática anterior.

A envoltória proposta precisa ser revista se forem adicionadas peças, alteradas dimensões/poses ou ocorrer inclinação relevante da base. A auditoria deve registrar roll/pitch ou a orientação observada. O círculo é centrado na origem da base, não no centro de massa nem no LiDAR.

## Evidências necessárias ao parecer final

| Critério | Evidência verificável |
|---|---|
| Robot e ambiente corretos | Modelo oficial, versões, mundo, parâmetros e hashes |
| Velocidade nominal fixa | Comandos de avanço com um único `v_nominal`; paradas/giros explicitados |
| Desvio causado pelo LiDAR | Scans, setores, estados e comandos temporalmente relacionados |
| Navegação efetiva | Trajetória, distância percorrida, mudança de rumo e retomada |
| Separação de obstáculos | Geometria/footprint, folga medida e contatos monitorados |
| Falha de percepção | Ensaios sem scan inicial e interrupção após movimento, com parada observada |
| Término controlado | Comandos finais zero, imobilidade observada e processos encerrados |
| Reprodutibilidade | Dados brutos, código, mundo, comandos, versões e tentativas preservados |

Resultados do simulador não comprovam segurança ou robustez universal em hardware. Um LiDAR planar não cobre obstáculos acima/abaixo de seu plano, materiais difíceis ou todas as oclusões. Esta prática não implica planejamento global, chegada a metas, SLAM, garantia de evitar becos sem saída, nem entrega ou aprovação acadêmica. A auditoria posterior deve declarar as falhas e os limites observados, além dos critérios satisfeitos.

## Resultado da aplicação do método

Os cinco cenários selecionados foram revisados independentemente e aprovados dentro do escopo ensaiado, com dados, critérios e limites em [AUDITORIA_INDEPENDENTE.md](AUDITORIA_INDEPENDENTE.md). Os relógios foram tratados separadamente: os headers de LaserScan desta execução usam época ROS/parede, a trajetória usa segundos Webots e a idade dos dados usa tempo monotônico. Uma tentativa que misturava os dois primeiros relógios na injeção de falha foi preservada, identificada como inadequada e substituída por reexecução corrigida no conjunto final.
