# A04-1 — árvore TF da base, LiDAR e quatro rodas

Execução em 18/10/2026 com **Gazebo Harmonic 8.15.0 e ROS 2 Jazzy**. As três poses de teste passaram nas **168 consultas tf2 realizadas**. Os seis filhos diretos de `base_link` reproduzem os valores do SRI4, página 27, e SRI4-TF, página 34. Os dados finais estão selecionados em `resultados/selected_run.json`: `attempts/20261018T202027Z`.

## Modelo e montagem

Foi criado um modelo didático local chamado `tf_demo_robot`, com quatro geometrias de rodas. Ele não é o TurtleBot3 Burger da prática anterior, que possui duas rodas e dimensões diferentes. O SDF não contém modelos remotos nem recursos externos. Nenhum pacote foi instalado e nenhuma prática anterior foi alterada.

O centro de `base_link` está inicialmente a 0,16 m do plano Z=0. A origem do modelo e a origem de `base_link` coincidem; isso está explícito no SDF e foi confirmado pelas poses dos links recebidas do simulador. A relação `world → base_link` é publicada a partir da **pose efetivamente observada no Gazebo**. O nome ROS `world` representa o referencial `tf_demo_world` do simulador, com os mesmos eixos e origem.

| Pai | Filho | X (m) | Y (m) | Z (m) | RPY (rad) |
|---|---|---:|---:|---:|---|
| `base_link` | `base_footprint` | 0 | 0 | −0,16 | 0, 0, 0 |
| `base_link` | `lidar_link` | 0 | 0 | +0,20 | 0, 0, 0 |
| `base_link` | `wheel_fl_link` | +0,18 | +0,14 | −0,03 | 0, 0, 0 |
| `base_link` | `wheel_fr_link` | +0,18 | −0,14 | −0,03 | 0, 0, 0 |
| `base_link` | `wheel_rl_link` | −0,18 | +0,14 | −0,03 | 0, 0, 0 |
| `base_link` | `wheel_rr_link` | −0,18 | −0,14 | −0,03 | 0, 0, 0 |

Cada filho tem exatamente um pai. Não há publicação de arestas inversas e não há ciclo entre `base_link` e `base_footprint`. As relações inversas e entre irmãos são obtidas por consulta tf2.

As rodas são cilindros de raio 0,13 m e largura 0,04 m. Somente a geometria visual do cilindro recebe rotação de π/2 em torno de X para orientar seu eixo; os **frames de montagem das rodas continuam com RPY zero**, conforme o enunciado. O LiDAR é representado por uma geometria local. Não houve geração de scan, mapeamento ou rotação de rodas nesta prática.

O modelo é estático, com juntas fixas. As mudanças de pose foram impostas pelo serviço `set_pose`, exclusivamente para verificar a montagem rígida e a composição das transformações. Elas não representam navegação física, controle de trajetória, giro real das rodas nem validação de contato com o solo.

## Fluxo realmente executado

1. O Gazebo publicou a pose do modelo e de seus sete links usando o plugin `PosePublisher`, a 20 Hz.
2. `ros_gz_bridge` converteu `gz.msgs.Pose_V` em `tf2_msgs/msg/TFMessage` no tópico separado `/tf_pratica/observed_poses`. Esse tópico é fonte de medição; não foi ligado diretamente à árvore TF final.
3. O nó ROS publicou `world → base_link` em `/tf` usando a translação, o quaternion e o timestamp recebidos para o modelo.
4. Um `StaticTransformBroadcaster` publicou os seis filhos diretos em `/tf_static`, **uma única vez**.
5. O `TransformListener` preencheu um `tf2_ros.Buffer`, e as consultas diretas, inversas e compostas foram feitas nesse buffer real.

As poses dos links recebidas do Gazebo foram preservadas junto das poses do modelo. Os links aparecem com nomes escopados, por exemplo `tf_demo_robot/wheel_fl_link`, relativos ao frame do modelo. Como `base_link` está na origem do modelo, seus offsets podem ser comparados diretamente com as seis transformações estáticas.

## Poses e resultados

| Caso | Posição de `base_link` no mundo (m) | Yaw | Timestamp simulado usado na consulta | Consultas aprovadas |
|---|---|---:|---:|---:|
| Identidade planar | (0; 0; 0,16) | 0° | 1,25 s | 56/56 |
| Translação | (1; −0,5; 0,16) | 0° | 1,65 s | 56/56 |
| Rotação | (1; −0,5; 0,16) | 90° | 2,05 s | 56/56 |

“Identidade planar” significa X=Y=0 e orientação inicial; não é a identidade 3D, pois a base permanece a Z=0,16 m. Após cada solicitação de pose, o teste aguardou sua confirmação pela observação do Gazebo e pelo menos mais 0,20 s de tempo simulado antes das consultas. Os instantes intermediários de mudança abrupta não foram tratados como trajetória navegada.

São oito frames no total: `world`, `base_link` e os seis filhos. Em cada pose, foram consultados todos os 56 pares ordenados entre frames distintos, totalizando 168 consultas. O erro máximo de translação contra a composição geométrica esperada foi **2,00148×10⁻¹⁶ m**; o erro angular calculado foi zero dentro da precisão numérica usada. Os critérios locais de aprovação foram erro de translação menor que 10⁻⁸ m e erro angular menor que 10⁻⁷ rad. Esses limites são escolhas de verificação numérica, não tolerâncias fornecidas pelo professor nem estimativas de erro de hardware.

Exemplos observados:

- A origem de `lidar_link` expressa em `base_footprint` está a **Z=0,36 m**.
- A origem da roda dianteira esquerda expressa em `lidar_link` está em **(0,18; 0,14; −0,23) m**.
- Após yaw=90°, a roda dianteira esquerda passa a **(0,86; −0,32; 0,13) m** no mundo. Isso confirma que os offsets foram rotacionados junto com a base, em vez de somados diretamente nos eixos globais.

## Tempo e assinante tardio

O tópico `/world/tf_demo_world/clock` do Gazebo foi ligado a `/clock`, e o nó de teste usou `use_sim_time=true`. As mensagens de pose e o `/tf` dinâmico carregam timestamps de **tempo de simulação**. Nos três casos, o `/clock` registrado no instante de consulta coincidia com o timestamp solicitado: 1,25 s, 1,65 s e 2,05 s.

As consultas usaram explicitamente `Time.from_msg(pose_observada.header.stamp)`. Não foi usado `Time(0)` para buscar a transformação mais recente. A semântica registrada é `lookup_transform(target, source, tempo)`: transformação que leva coordenadas expressas em `source` para `target`.

Um novo endpoint de assinatura de `/tf_static`, com QoS RELIABLE e TRANSIENT_LOCAL, foi criado cerca de um segundo depois da primeira publicação. Ele recebeu os seis filhos em **0,000798 s** de tempo de parede, sem nenhuma nova chamada ao broadcaster estático. Isso verifica a retenção para um assinante tardio nessa execução. O relógio monotônico foi usado somente para timeout, latência de recepção e registro operacional; não foi misturado com o tempo simulado das consultas.

## Evidências preservadas

Na execução selecionada foram preservados:

- **47 lotes de poses observadas** do Gazebo;
- **41 mensagens dinâmicas `/tf` enviadas e 41 gravadas**;
- **1 mensagem `/tf_static`**, com os seis filhos;
- **1.915 mensagens `/clock` recebidas pelo gravador**;
- 168 resultados tf2, incluindo timestamps solicitados/retornados, resultados medidos, esperados e erros.

O registro de `/clock` é o fluxo recebido pelo processo gravador, não uma promessa de armazenar todo tick interno do simulador. Chamadas bloqueantes ao serviço de pose podem produzir lacunas no registro intermediário; os três timestamps utilizados na verificação estão presentes e coerentes.

Arquivos principais:

- `resultados/selected_run.json`: execução e SDF selecionados.
- `resultados/summary.json`, `poses_testadas.json`, `lookups.json` e `lookups.csv`: resultados estruturados.
- `resultados/late_static_subscriber.json`: evidência de assinatura tardia.
- `resultados/capture_statistics.json`: contagens e erros máximos.
- `resultados/provenance_checks.json`: **10 verificações aprovadas** e hashes SHA-256 dos dados, SDF e snapshots.
- `resultados/process_cleanup.json`: confirmação de que os processos criados foram encerrados.
- `attempts/20261018T202027Z/captures/`: mensagens brutas `/tf`, `/tf_static`, poses, `/clock`, respostas do serviço e resultados originais.
- `attempts/20261018T202027Z/scripts/`: cópias exatas dos scripts associados à execução.
- `attempts/20261018T202027Z/execution.json`: comandos, versões, domínio ROS, partition Gazebo, timestamps de parede e encerramento dos grupos de processos.

## Repetição curta e melhoria do registro

A primeira execução (`attempts/20261018T201734Z`) também aprovou as 168 consultas, mas gravou 40 das 41 publicações dinâmicas: a última transformação chegou ao buffer tf2 e foi consultada, enquanto a callback separada do gravador ainda estava pendente no encerramento. O histórico foi preservado.

O encerramento foi ajustado para parar novas publicações TF e processar callbacks pendentes durante 0,30 s. A prática foi repetida, produzindo a seleção final com **41 envios e 41 capturas**. Nenhum valor de transformação nem resultado anterior foi reescrito para simular a mensagem ausente.

## Ambiente e reprodução

ROS 2 Jazzy, Gazebo Sim 8.15.0, `ros_gz_bridge` 1.0.24, `tf2_ros` 0.36.23 e `rclpy` 7.1.12, no Ubuntu 24.04/WSL existente. O domínio ROS usado foi **197**, com descoberta localhost e partition Gazebo exclusivo por execução. Os processos foram criados em grupos próprios; somente esses grupos foram encerrados. A prática não abriu nem controlou um robô físico.

No WSL, carregue `/opt/ros/jazzy/setup.bash` e execute `scripts/run_experiment.py` com Python 3. Cada execução cria uma pasta nova com timestamp em `attempts/`, gera o SDF local e grava um snapshot dos scripts. Ao terminar com sucesso, atualiza `resultados/selected_run.json` e as cópias dos resultados. O ensaio tem timeout de parede e limpeza no bloco final, inclusive em caso de erro.

Esta prática demonstra montagem de referenciais, publicação estática, composição, inversão, rotação global, consulta temporal e entrega tardia de TF estático. Não demonstra LiDAR funcional, mapeamento em `odom`, cinemática de rodas em movimento ou navegação; essas são práticas separadas.
