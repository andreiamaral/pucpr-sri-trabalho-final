# A05-1 — PID para chegar a uma posição com TurtleBot3

Plano e critérios definidos em 18/10/2026, antes dos ensaios. Esta prática cobre o item 1 da [página 19 de SRI5](fontes/SRI5-pagina-019.png): navegar com TurtleBot3 até uma posição desejada usando PID. A página não determina simulador, ganhos, metas, tolerâncias ou quantidade de repetições. Os números abaixo são escolhas desta prática, não exigências atribuídas ao professor. Fuzzy e a combinação PID/Fuzzy dos itens 2 e 3 ficam fora desta execução.

## Fundamentação e adaptação

As [páginas 7](fontes/SRI5-pagina-007.png), [8](fontes/SRI5-pagina-008.png), [9](fontes/SRI5-pagina-009.png) e [10](fontes/SRI5-pagina-010.png) apresentam `u=Kp·e + Ki·∫e dt + Kd·de/dt`. A derivada responde à variação observada; a metáfora de antecipação não é uma previsão infalível. A [página 11](fontes/SRI5-pagina-011.png) discute sintonia e usa os tópicos do turtlesim.

O [exemplo original preservado](fontes/PID_turtlebot_original.py) recebe `turtlesim/Pose`, aplica P linear e calcula PID angular com `Ki=0`. Ele é referência didática; copiá-lo literalmente não executaria o TurtleBot3 nem demonstraria uma contribuição integral não nula. Aqui o modelo oficial TurtleBot3 Burger do Webots usa ROS 2 Jazzy, encoders de rodas, odometria diferencial e comandos `geometry_msgs/Twist`. Não se afirma usar o plugin `pid_controller` do ros2_control: o PID é implementado e registrado explicitamente para permitir auditoria.

## Contrato de controle e relógios

Com alvo fixo `(gx,gy)` no referencial `odom`, odometria `(x,y,ψ)`, usar `ρ=hypot(gx−x,gy−y)` e `α=atan2(sin(atan2(gy−y,gx−x)−ψ),cos(...))`. A [página 12 de SRI5](fontes/SRI5-pagina-012.png), inspecionada na imagem porque o texto extraído não contém o código, mostra a distância euclidiana, `atan2` e a normalização angular por laços equivalentes. O alvo especifica posição XY; não exige orientação final. O comando linear é não negativo: para alvos atrás do robô, primeiro se gira e depois se avança. Não usar teletransporte, trajetória predefinida ou truth para gerar o comando.

Cada atualização usa `dt` entre carimbos de odometria aceitos, finitos e estritamente crescentes; `dt_origin_stamp_ns` preserva também a origem do primeiro intervalo, vindo da fase de aquecimento. A pose do `Odometry` pertence a `header.frame_id=odom`; sua velocidade pertence ao referencial filho `base_link`. O adaptador publica `/clock` com o tempo nativo do simulador. Este controlador lê esse tópico manualmente e calcula a dinâmica com os carimbos recebidos; o timer é de parede e não usa o relógio ROS como tempo simulado. Consumidores que optarem por consultar o relógio ROS necessitam `use_sim_time`. Prevê-se rejeitar carimbos repetidos/regressivos, intervalos inválidos, valores não finitos e quaternions fora da norma; a presença de verificações no código não prova o comportamento desses caminhos não injetados. A auditoria final registra uma limitação específica da serialização de NaN. O primeiro cálculo não inventa derivada a partir de erro anterior zero.

O watchdog usa relógio monotônico de parede para detectar ausência de dados, inclusive se a simulação parar, e uma verificação complementar da idade em tempo simulado. Ambos têm limiar de `0,5 s`; o evento registra qual relógio disparou. Não subtrair tempo simulado de tempo monotônico. Registrar separadamente: última odometria válida, instante da injeção de falha, decisão de parada, primeiro comando zero e movimento observado. Uma ordem de parada não prova imobilidade instantânea. A injeção desta prática ignora odometria no consumidor após `3 s`, mantendo o publisher e os dados brutos; ela simula perda da realimentação para o controle, não interrupção física da rede.

## Sintonia proposta antes dos ensaios

| Canal | Kp | Ki | Kd | Saída |
|---|---:|---:|---:|---|
| Distância `ρ` | 0,8 | 0,03 | 0,08 | `0 ≤ v ≤ 0,15 m/s` |
| Rumo `α` | 2,2 | 0,05 | 0,15 | `−0,8 ≤ ω ≤ 0,8 rad/s` |

Usar os mesmos ganhos nos três alvos. Antes da primeira execução, a revisão conjunta reduziu o limite linear inicialmente proposto de `0,18` para `0,15 m/s`: com raio `0,033 m`, separação nominal `0,16 m` e `|ω|≤0,8`, toda a combinação de saídas passa a exigir no máximo `(0,15+0,08×0,8)/0,033 = 6,484849 rad/s`, abaixo do `maxVelocity=6,67 rad/s` do motor no PROTO oficial. Os ganhos não mudaram. A derivada recebe filtro de primeira ordem com `τ=0,12 s`. A diferença angular da derivada também é normalizada em `[-π,π]`, para não criar um salto artificial de `2π`. Registrar a recorrência exata do filtro e a ordem entre integração, cálculo dos termos e saturação; a auditoria refará essa sequência a partir dos erros e tempos brutos.

Aplicar limites explícitos à integral e anti-windup por integração condicional: não acumular um incremento que empurre ainda mais uma saída já saturada; permitir redução da saturação. Congelar a integral linear durante giro prioritário e confirmação de chegada. Usar histerese: giro prioritário quando `|α|>0,55 rad`, retomada do avanço quando `|α|<0,20 rad`. Limpar estados acumulados ao finalizar ou reiniciar o controlador. A integral e a derivada devem ser efetivamente não nulas em algum trecho válido de cada canal no conjunto de ensaios, não apenas ter ganhos não nulos na configuração.

## Cenários e critérios de aceitação

1. Três metas independentes, partindo da origem de cada ensaio: `(1,2;0)`, `(1,2;1)` e `(-0,8;-0,6)` metros. Ambiente livre; sem navegação entre obstáculos nesta prática. Critério de chegada: `ρ≤0,035 m` em odometria por pelo menos `0,5 s` de tempo simulado com comando zero. Manter registro por pelo menos `1 s` após o terminal e conferir, na janela final, velocidades observadas menores que `0,005 m/s` e `0,005 rad/s`. Se sair da faixa antes da confirmação, não declarar chegada. Adotou-se também, antes da coleta, o limite diagnóstico de erro físico XY final `≤0,08 m`, calculado com truth alinhada à origem do primeiro par válido de encoders; ele avalia o conjunto odometria/controle e não alimenta o controlador nem constitui requisito do professor.
2. Perda de odometria após `3 s`: demonstrar movimento antes da perda, ativação do watchdog, comandos zero depois e desaceleração/parada observada. Medir latência na mesma base temporal; tolerância de resposta é o timeout configurado mais o período do verificador e atraso observado de agendamento, sem alegar garantia de tempo real.
3. Timeout de missão de `2 s`: produzir estado terminal de timeout e parada, sem atribuir chegada ao alvo. Registrar início, deadline, evento e primeiro comando zero em tempo simulado; avaliar a desaceleração com truth separadamente.

Esses cinco ensaios são demonstrações determinísticas de casos escolhidos. Uma passagem não demonstra robustez universal, sintonia ótima, superioridade sobre P/PI, resposta sob ruído, carga variável, piso real ou estabilidade global. Se for necessário mudar a sintonia, preservar a tentativa e explicar o motivo antes de repetir os casos afetados.

## Evidências e recálculo independente

Preservar configuração, fontes executadas, hashes, mundo, encoders nativos, odometria publicada/recebida, relógio, comandos publicados/aplicados e truth nativa. Para cada etapa de controle registrar `stamp`, `dt`, pose usada, `ρ`, `α`, P/I/D, integral anterior/candidata/final, derivada bruta/filtrada, soma antes da saturação, saída, estado do gate e motivo do anti-windup. A auditoria não importará o controlador nem executará o simulador.

Reintegrar os encoders por formulação independente de arco diferencial. A odometria começa no primeiro par válido de encoders; raio `0,033 m`, separação física nominal `0,16 m` e separação efetiva `0,16×1,112=0,17792 m` são documentados com a cópia/hash da configuração oficial Webots. Truth é transformada para a origem inicial só para comparar posição e trajetória; não alimenta a estimativa nem o PID. Avaliar erro final em odom e truth, distância percorrida, tempo até chegada, variação/limites dos comandos, contribuições P/I/D e erro odom/truth. Não chamar diferença entre trajetória odométrica e truth de erro do PID isoladamente.

Tolerância de recálculo do mesmo dado: `1e−9` para escalares/transformações, ajustável apenas com justificativa numérica registrada. Não usar essa tolerância como especificação de precisão física. Contar todas as amostras válidas e declarar lacunas de inicialização, descartes ou tentativas anteriores.

## Fontes oficiais consultadas em 18/10/2026

- [ROS 2 — definição de Odometry, branch Jazzy](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/nav_msgs/msg/Odometry.msg): referenciais da pose e da velocidade.
- [ROS 2 — Clock and Time](https://design.ros2.org/articles/clock_and_time.html): `/clock`, `use_sim_time`, relógio monotônico e saltos de tempo.
- [ros2_control Jazzy — PID Controller](https://control.ros.org/jazzy/doc/ros2_controllers/pid_controller/doc/userdoc.html): ganhos separados, limites de saída, anti-windup e publicação de estado. Serve de referência conceitual; não é o controlador executado aqui.
- [Webots ROS 2, versão 2025.0.0 — ros2control.yml do TurtleBot3](https://raw.githubusercontent.com/cyberbotics/webots_ros2/2025.0.0/webots_ros2_turtlebot/resource/ros2control.yml): raio, separação nominal e multiplicador da odometria.
- [ROBOTIS — características TurtleBot3](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/): identificação da plataforma. Os limites usados neste experimento são os definidos acima, não uma certificação do equipamento físico.

As páginas de slides e o exemplo original estão copiados em `fontes/`, sem alterações, para funcionar no ZIP e na pasta Desktop. Fechamento: os cinco ensaios concluíram na primeira tentativa e passaram em 160 verificações independentes. Resultados efetivamente observados, fontes e limitações adicionais estão em `AUDITORIA_INDEPENDENTE.md` e `.json`, incluindo a diferença entre comando zero e parada física e o caminho de dados NaN não testado.
