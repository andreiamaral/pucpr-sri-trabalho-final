# A04-1 — método e critérios da árvore TF

Prática de referenciais do material de Sistemas Robóticos Inteligentes, conferida por leitura do texto e inspeção das imagens: [SRI4, p.27 — texto](fontes/SRI4-pagina-027.txt), [imagem](fontes/SRI4-pagina-027.png); [SRI4-TF, p.34 — texto](fontes/SRI4-TF-pagina-034.txt), [imagem](fontes/SRI4-TF-pagina-034.png). As quatro cópias preservam os arquivos extraídos originais. As duas páginas especificam os mesmos seis referenciais relativos a `base_link`.

## Geometria exigida

| Filho direto de `base_link` | X (m) | Y (m) | Z (m) | Roll, pitch, yaw (rad) |
|---|---:|---:|---:|---|
| `base_footprint` | 0 | 0 | −0,16 | 0, 0, 0 |
| `lidar_link` | 0 | 0 | +0,20 | 0, 0, 0 |
| `wheel_fl_link` | +0,18 | +0,14 | −0,03 | 0, 0, 0 |
| `wheel_fr_link` | +0,18 | −0,14 | −0,03 | 0, 0, 0 |
| `wheel_rl_link` | −0,18 | +0,14 | −0,03 | 0, 0, 0 |
| `wheel_rr_link` | −0,18 | −0,14 | −0,03 | 0, 0, 0 |

Eixos destros: X para frente, Y para esquerda e Z para cima; distâncias em metros e ângulos em radianos, conforme [REP 103](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0103.rst). Assim, FL/FR são rodas dianteiras e RL/RR traseiras. O quaternion identidade em ordem ROS `(x,y,z,w)` é `(0,0,0,1)`.

O executor deve representar um modelo didático com quatro rodas e esses deslocamentos. A geometria do Burger de duas rodas da prática anterior não satisfaz esse enunciado. As dimensões visuais adicionais são escolhas de representação, não dimensões fornecidas pelo professor. Uma rotação interna do cilindro visual para mostrar o eixo da roda não altera o referencial de montagem exigido.

## Árvore e escopo

Serão oito frames, sete arestas: `world → base_link` e os seis filhos da tabela. Cada filho terá um único pai e uma única autoridade; sem ciclos. As inversas são calculadas pelo TF2, não publicadas como novas arestas. `world → base_link` deve vir da pose observada do modelo no simulador; não basta retransmitir a pose pedida ao serviço.

A [REP 105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst) estabelece a árvore e os significados de `base_link`, `odom` e `map`, mas não define `base_footprint` nem impõe uma direção para sua aresta. Portanto, o enunciado `base_link → base_footprint` não viola essa REP. Esta prática usa `world` como referência verdadeira do simulador, sem apresentar a mudança imposta de pose como odometria, localização ou navegação. Não acrescenta artificialmente `map` e `odom`.

Com base em Z=0,16 m, roll=pitch=0, o footprint fica no plano Z=0, o LiDAR em Z=0,36 m e os centros das rodas em Z=0,13 m. O deslocamento fixo do footprint é adequado às poses planares ensaiadas. Ele não implementa uma projeção dinâmica ao chão sob inclinação ou mudança de altura. Como contraste de escopo, a [REP 120](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0120.rst) discute footprint de humanoides, cuja relação com a base pode variar; não é uma especificação mecânica deste robô didático.

As seis relações internas são constantes e serão publicadas com `StaticTransformBroadcaster`. Esse uso é apropriado para sensores e partes que não se movem em relação à base, segundo o [tutorial Jazzy](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Static-Broadcaster-Py.rst). Os frames das rodas representam montagem fixa nesta atividade; não houve acionamento, encoder ou rotação angular das rodas. Um estudo de rodas girando exigiria juntas/TF dinâmicas próprias.

## Tempo e consultas

Publicador e consumidor TF devem usar `use_sim_time=true`, com uma fonte `/clock` do simulador. A pose observada e a TF dinâmica precisam conservar o tempo da mesma observação. Tempo monotônico de parede serve para limites operacionais de espera; não deve ser subtraído do carimbo simulado. A documentação [Clock and Time](https://design.ros2.org/articles/clock_and_time.html) distingue essas escalas e prevê relógio simulado pausável ou com saltos. A inicialização deve esperar uma observação temporal válida.

As três poses impostas por serviço testam orientação e translação. Confirmar sucesso do serviço e conferir a pose efetivamente observada antes de recolher consultas. Não avaliar interpolações TF entre poses teleportadas como movimento físico real. Consulta com tempo zero significa a transformação mais recente disponível, não o instante simulado zero; guardar também o carimbo efetivamente retornado. Preferir consultas no mesmo carimbo observado para comparar diretas, inversas e composições. A semântica `lookup_transform(target, source, time)` está no [código oficial Jazzy](https://raw.githubusercontent.com/ros2/geometry2/jazzy/tf2_ros_py/tf2_ros/buffer_interface.py).

Registrar `/tf`, `/tf_static`, `/clock`, pose observada, respostas do serviço e resultados das consultas, além do código/modelo executados com hashes. A durabilidade `TRANSIENT_LOCAL` de `/tf_static` permite receber as transformações estáticas ao conectar um consumidor mais tarde; o [publicador oficial](https://raw.githubusercontent.com/ros2/geometry2/jazzy/tf2_ros_py/tf2_ros/static_transform_broadcaster.py) usa essa política. Se houver consumidor tardio no ensaio, registrar o resultado concretamente; não declarar esse teste apenas pela configuração.

## Recálculo independente

Denote `T_A_B = [R_A_B, t_A_B]` a pose de B expressa em A. Para um ponto de B: `p_A = R_A_B p_B + t_A_B`. Essa convenção explicita o sentido da transformação descrita em [TransformStamped](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/geometry_msgs/msg/TransformStamped.msg).

Composição: `T_A_C = T_A_B T_B_C`. Inversa: `R_B_A = R_A_Bᵀ`, `t_B_A = −R_A_Bᵀ t_A_B`. Assim, a inversa não é apenas negar a translação quando existe rotação. Para yaw ψ da base: `x_world=x_base+cos(ψ) dx−sin(ψ) dy`, `y_world=y_base+sin(ψ) dx+cos(ψ) dy`, `z_world=z_base+dz`.

Critérios diagnósticos a aplicar aos resultados:

1. As sete arestas e os oito nomes devem coincidir com a árvore declarada, sem pai duplicado ou ciclo; os seis offsets/rotações estáticos coincidem com as páginas.
2. As três poses são observadas no simulador e incluem mudança de translação e de yaw; não se aprovam três cópias da mesma pose.
3. Todas as translações/rotações são finitas, quaternions têm norma unitária e matrizes são ortogonais com determinante +1. Comparações de quaternion respeitam a equivalência `q` e `−q`.
4. Recalcular poses globais dos seis filhos a partir da base observada e offsets. Conferir também pelo menos uma inversa com rotação e uma composição entre filhos, com o mesmo tempo de referência.
5. Aplicar transformação e inversa a um ponto não nulo, verificando retorno ao ponto inicial; verificar `T × T⁻¹ = I`. Não usar só a origem, que não exercita completamente a rotação.
6. Conferir consistência entre carimbos dinâmicos, pose observada e `/clock`; separar carimbo estático de validade temporal. Relatar faltas/extrapolações e qualquer consulta obtida de pose anterior.
7. Preservar tentativas falhas e selecionar explicitamente a execução avaliada. Não transformar sucesso matemático em alegação de navegação, SLAM, mapeamento A04-2 ou validação física.

Para recálculos determinísticos com os mesmos dados, usar como alvo erro de translação/composição até `1e−9 m` e erro matricial até `1e−9`; para confirmação da pose solicitada contra a observada, tolerância de `1e−6 m/rad` é suficiente neste ensaio controlado. Estes são critérios de conferência numérica escolhidos para a prática, não limites fornecidos pelo professor ou garantias do simulador. Registrar os erros efetivos e justificar qualquer tolerância diferente, sem ocultar a discrepância.

Documento de método preparado em 18/10/2026. A execução final `attempts/20261018T202027Z` foi conferida em [AUDITORIA_INDEPENDENTE.md](AUDITORIA_INDEPENDENTE.md): 168 consultas em três poses, 50 verificações independentes satisfeitas. A primeira tentativa foi preservada, e o parecer explica a repetição para completar a captura TF. O SDF final usa somente visuais e frames estáticos, sem sensor LiDAR ativo, colisões ou spin das rodas; o plano Z=0 é uma referência geométrica.
