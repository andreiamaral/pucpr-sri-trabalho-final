# A05-2 — Fuzzy para navegação até um alvo no TurtleBot3

Protocolo metodológico iniciado em 18/10/2026, antes da coleta. A prática segue o **item 2 da [página 19 de SRI5](fontes/SRI5-pagina-019.png)**: repetir com Fuzzy a navegação do TurtleBot3 até uma posição desejada. O item 1 (PID) foi executado anteriormente e permanece preservado. O item 3, combinação de PID para posição com Fuzzy para desvio por LiDAR, **continua pendente e não será executado nesta rodada**.

A [página 18](fontes/SRI5-pagina-018.png) propõe uma aplicação em MATLAB. **Essa demonstração MATLAB não está sendo executada aqui.** O item 2 da página 19 não fixa linguagem ou simulador, e os exemplos fornecidos também incluem Python/turtlesim. Esta rodada adapta a tarefa ao TurtleBot3 Burger oficial no Webots com ROS 2 Jazzy. A conclusão de A05-2 não deve apagar a distinção entre os exemplos Python, a demonstração MATLAB e o exercício no robô.

## Fontes da aula e escolhas desta aplicação

As [páginas 13](fontes/SRI5-pagina-013.png), [14](fontes/SRI5-pagina-014.png), [15](fontes/SRI5-pagina-015.png), [16](fontes/SRI5-pagina-016.png) e [17](fontes/SRI5-pagina-017.png) apresentam graus de pertinência, fuzzificação, regras e defuzzificação por centroide. A [página 12](fontes/SRI5-pagina-012.png) define distância euclidiana e erro angular desejado menos atual, normalizado em `[-π,π]`. As imagens foram inspecionadas porque a extração TXT da página 12 omite o código incorporado.

Foram preservados [Fuzzy_linear.py](fontes/Fuzzy_linear.py), [Fuzzy_angular.py](fontes/Fuzzy_angular.py), [Fuzzy_turtlebot.py](fontes/Fuzzy_turtlebot.py) e [Fuzzy.m](fontes/Fuzzy.m). O exemplo Python integrado usa **P linear e Fuzzy angular no turtlesim**; ele não é um controlador completo dos dois canais do TurtleBot3. O arquivo MATLAB fornecido tem a chamada Fuzzy comentada e usa comandos proporcionais, portanto também não comprova uma execução Fuzzy pronta. A nova aplicação terá inferência Fuzzy em distância e rumo, com termos, universos, regras, operadores e defuzzificação documentados explicitamente. Os números desses conjuntos são escolhas da prática, não parâmetros atribuídos ao professor.

Há uma divergência de sinal a registrar: a regra 3 da página 16 diz erro angular positivo grande → velocidade angular negativa rápida. Com o erro **desejado−atual** da página 12 e a convenção ROS de yaw positivo anti-horário, essa regra giraria para o lado que aumenta o erro em casos ordinários. O exemplo `Fuzzy_angular.py` associa entradas positivas às saídas positivas. Será adotada essa convenção coerente: `α>0 → ω>0`, `α<0 → ω<0`. Os nomes informais “Direita/Esquerda” do exemplo não substituem a definição matemática do sinal. O documento original será preservado; a divergência será explicada, sem alterar a fonte.

## Condições comuns ao PID e critérios prévios

Usar o mesmo Burger, raio de roda `0,033 m`, separação nominal `0,16 m`, separação efetiva da odometria `0,17792 m`, piso livre, semente, passo básico de 20 ms e origem no primeiro par válido de encoders. A odometria é estimada dos sensores nativos de roda; truth é usada apenas para avaliar trajetória e erro físico, alinhada à origem inicial. Não realimentar o Fuzzy com truth nem impor poses durante a navegação.

Os alvos independentes são `(1,2;0)`, `(1,2;1)` e `(-0,8;-0,6)` metros em `odom`. Eles especificam posição XY, sem orientação final. Adotar os mesmos limites `v∈[0;0,15] m/s`, `ω∈[-0,8;0,8] rad/s`, histerese de giro prioritário `0,55/0,20 rad`, aquecimento de `0,6 s`, confirmação de chegada por `0,5 s` com `ρ≤0,035 m`, hold terminal `≥1 s` e diagnóstico físico final `≤0,08 m`. Conferir também `hypot(vx_world,vy_world)<0,005 m/s` e `|wz_world|<0,005 rad/s` na janela final de 0,5 s.

Os limites de v/ω combinados exigem no máximo `(0,15+0,08×0,8)/0,033=6,484849 rad/s` por roda, abaixo do máximo do modelo oficial de 6,67 rad/s. Esses limites, metas e tolerâncias foram escolhidos para a prática comparativa, e não prescritos em SRI5.

Além das três chegadas, repetir a perda de odometria para o consumidor após `3 s` (publisher e registro continuam), com watchdog de `0,5 s`, e timeout de missão de `2 s` para alvo `(3;0)`. Os dois devem terminar no estado de falha esperado e parar, sem declarar chegada. A proteção adicional para dados não finitos será testada na **nova implementação**, sem modificar o PID histórico, cujo logger JSON pode lançar antes de registrar `INVALID_ODOM` quando recebe NaN.

## Inferência, sinais e rastreabilidade

Calcular `ρ=hypot(gx−x,gy−y)` e `α=wrap(atan2(gy−y,gx−x)−yaw)` a partir da odometria aceita. Registrar cobertura dos domínios de entrada, funções de pertinência e pesos de todas as regras; não usar uma simples função proporcional rotulada como Fuzzy. O conjunto de saída agregado deve ter área positiva nos casos ativos e produzir valor finito dentro do universo. Saturar/clipping e qualquer gate externo à inferência precisam estar identificados separadamente.

Antes da execução, congelar a configuração de Mamdani (ou outra família escolhida e justificada): triângulos/trapézios, operadores de conjunção/implicação/agregação, resolução do universo e fórmula de defuzzificação. Conferir casos de fronteira, sobreposição, saída angular zero/simétrica e direção de giro. O recálculo independente usará outra formulação de área/momento quando houver centroide; não importará funções do executor. Se o centroide for calculado por amostragem, explicitar que ele aproxima a curva contínua, indicando o passo e avaliando a sensibilidade numa malha mais fina sem executar o robô.

### Configuração revisada antes da primeira execução

Adotaram-se dois sistemas **Mamdani SISO independentes**, com implicação por mínimo e agregação por máximo. Cada regra tem um único antecedente, portanto não há conjunção entre `ρ` e `α` dentro da inferência; o gate de alinhamento é externo. A regra associa cada termo de entrada ao termo de saída da mesma linha:

| Canal | Termo de entrada e função | Termo de saída e função |
|---|---|---|
| Linear, metros → m/s | `very_near`: trap `[0;0;0,03;0,10]` | `slow`: tri `[0;0,02;0,04]` |
| Linear | `near`: tri `[0,03;0,15;0,35]` | `medium`: tri `[0,03;0,065;0,10]` |
| Linear | `far`: trap `[0,15;0,50;4;4]` | `fast`: trap `[0,09;0,15;0,15;0,15]` |
| Angular, rad → rad/s | `negative_big`: trap `[-π;-π;-0,6;-0,15]` | `negative_fast`: trap `[-0,8;-0,8;-0,65;-0,4]` |
| Angular | `negative`: tri `[-0,6;-0,15;0]` | `negative_slow`: tri `[-0,5;-0,25;0]` |
| Angular | `zero`: tri `[-0,15;0;0,15]` | `zero`: tri `[-0,08;0;0,08]` |
| Angular | `positive`: tri `[0;0,15;0,6]` | `positive_slow`: tri `[0;0,25;0,5]` |
| Angular | `positive_big`: trap `[0,15;0,6;π;π]` | `positive_fast`: trap `[0,4;0,65;0,8;0,8]` |

`tri[a;b;c]` e `trap[a;b;c;d]` são lineares por partes; vértices repetidos formam ombros. Entradas são limitadas aos universos `[0;4] m` e `[-π;π] rad`. Na saída linear `[0;0,15]` há 301 pontos, passo `0,0005 m/s`; na angular `[-0,8;0,8]` há 401 pontos, passo `0,004 rad/s`. Calculam-se `A≈trapézios(μ)` e `M≈trapézios(u·μ)`, retornando `M/A`. A segunda quadratura **não equivale ao momento analítico exato da interpolação linear de μ**; essa diferença será medida na auditoria. Não há fallback proporcional se a área for vazia: isso gera falha de inferência.

O termo lento tem centroide positivo mesmo a distância zero; a máquina de estados de chegada impõe comando zero antes de aplicar a inferência nessa faixa. Os extremos dos centroides não precisam atingir os limites de velocidade, e essa diferença de velocidade efetiva será considerada na comparação com PID. A configuração será a mesma nos seis cenários: três chegadas, perda de odometria, timeout e regressão NaN. O sexto injeta NaN apenas em uma cópia local de x após 3 s, preserva a mensagem ROS original, espera `INVALID_ODOM` e não participa da comparação de desempenho PID/Fuzzy.

Guardar por etapa os carimbos de odometria, pose usada, `ρ`, `α`, pertinências, ativação de regras, agregação/área/momento, saída Fuzzy e comando após gate/limites. O relógio de dinâmica é simulado; watchdog e publicação usam o monotônico com campos próprios. Registrar qual relógio dispara a proteção, sem subtrair bases temporais diferentes. Medir separadamente decisão, publicação de zero, aplicação no driver e primeira janela física estável. O último `/clock` recebido no terminal pode incluir atraso de comunicação; não é o instante exato da decisão dentro do simulador.

## Auditoria e comparação descritiva

Preservar todas as tentativas, modelos, configurações e scripts executados. Reintegrar os encoders por formulação independente, conferir mensagens ROS, cada inferência, os estados de giro/chegada, comandos, paradas e contabilidade das amostras. Tolerância de recálculo dos mesmos dados: `1e−9`, com justificativa explícita se for necessário separar erro de discretização de erro aritmético. Verificações de cobertura/simetria em malha são testes numéricos das funções, não novas simulações de navegação.

O [baseline PID local](baseline_pid/README.md) preserva cópias verificáveis dos três ensaios de chegada e relatórios originais, sem alterar o pacote anterior. Comparar erro final em odom/truth, percurso, tempo desde o primeiro comando de controle até o terminal e comportamento de parada, usando as mesmas definições. Uma execução por controlador/cenário permite comparação descritiva; **não demonstra superioridade estatística, estabilidade global ou sintonia ótima**. Qualquer diferença de limites, sensores, condições ou definição temporal precisa aparecer no relatório, não ser atribuída automaticamente ao algoritmo.

## Fontes técnicas oficiais consultadas

- [scikit-fuzzy — sistema de controle e inferência Mamdani](https://scikit-fuzzy.readthedocs.io/en/latest/api/skfuzzy.control.html): estrutura de antecedentes/consequentes/regras e etapas de inferência; não implica que a nova aplicação utiliza essa biblioteca.
- [scikit-fuzzy — implementação de centroide](https://raw.githubusercontent.com/scikit-fuzzy/scikit-fuzzy/master/skfuzzy/defuzzify/defuzz.py): integração de áreas e momentos entre amostras de uma curva linear por partes, consultada como referência matemática.
- [ROS REP-103](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0103.rst): metros, radianos, eixos x para frente/y para esquerda/z para cima e yaw anti-horário positivo.
- [ROS 2 Jazzy — Odometry](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/nav_msgs/msg/Odometry.msg): pose no frame pai e velocidade no frame filho.
- [Webots ROS 2 2025.0.0 — calibração TurtleBot3](https://raw.githubusercontent.com/cyberbotics/webots_ros2/2025.0.0/webots_ros2_turtlebot/resource/ros2control.yml): raio, separação nominal e multiplicador de odometria preservados.

Os slides e exemplos originais foram copiados em `fontes/`, sem mudanças. Fechamento: os seis ensaios passaram na primeira tentativa e a auditoria independente aprovou 214 verificações. O parecer registra a comparação descritiva com PID, as correções angulares adicionais desta sintonia Fuzzy, o erro de quadratura, as paradas físicas e a regressão NaN. O item 3 híbrido e a demonstração MATLAB permanecem fora desta execução.
