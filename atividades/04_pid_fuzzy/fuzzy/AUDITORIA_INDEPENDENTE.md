# A05-2 — auditoria independente do Fuzzy e comparação com PID

**Parecer: aprovado no escopo dos seis ensaios, com 214 de 214 verificações satisfeitas.** Os três alvos foram alcançados, e perda de odometria, timeout e NaN local produziram os estados de falha esperados e parada física. Todas as tentativas concluíram na primeira execução, com as mesmas funções e regras Fuzzy. Não houve nova sintonia para melhorar o resultado depois de observar a comparação.

Estamos seguindo o **item 2 da [página 19 de SRI5](fontes/SRI5-pagina-019.png)**: fazer com Fuzzy a navegação até a posição desejada. O item 3, híbrido PID/Fuzzy com LiDAR, permanece pendente. A demonstração **MATLAB da página 18 não foi executada** nesta rodada. O exercício no TurtleBot3 foi implementado em Python/ROS 2; os exemplos originais e as adaptações estão explicados no [método](METODO_E_CRITERIOS.md).

O [script independente](audit_fuzzy.py) usa apenas a biblioteca padrão, não importa o controlador e não executa o simulador. Reproduz-se com `python audit_fuzzy.py`. O [JSON de auditoria](AUDITORIA_INDEPENDENTE.json) contém `all_passed=true`, `check_count=214`, `failed_count=0`, métricas e **289 hashes**. O arquivo `audit_run.log` corresponde à última execução completa. A [comparação numérica](resultados/comparacao_pid_fuzzy.json) é recalculada dos dados nativos de ambos os controladores; o PID original permanece intacto e o [baseline local](baseline_pid/README.md) registra 42 cópias exatas.

## Inferência e recálculo

Conferi o TurtleBot3 Burger oficial, o mundo livre, a calibração, a origem da odometria, a integração dos encoders, mensagens ROS/TF e cada etapa de inferência. Truth foi usada apenas como referência de avaliação. Os limites, alvos, tolerâncias e estado de chegada são iguais aos do PID. A orientação final não é prescrita: o objetivo é posição XY.

A aplicação utiliza **dois Mamdani SISO**, com implicação por mínimo, agregação por máximo e centroide aproximado por quadratura trapezoidal. Há três regras lineares e cinco angulares. Ambas as velocidades vêm de inferência Fuzzy; o gate de giro prioritário e a confirmação de chegada são externos. Isso adapta os exemplos de aula: `Fuzzy_turtlebot.py` original usa P linear e Fuzzy angular no turtlesim.

A convenção de sinal segue a página 12: erro angular desejado−atual, yaw positivo anti-horário. Assim, erro positivo produz giro positivo, como no exemplo angular. A regra 3 da página 16 apresenta o sinal oposto; essa divergência está documentada e a fonte foi preservada sem edição.

Foram conferidas **3.052 amostras nativas de encoders e de truth, cada**, **2.950 mensagens de odometria**, **2.341 etapas Fuzzy/settling** e **3.905 publicações de comando**. Destas etapas, **2.265** calcularam cada um dos dois canais; as demais registraram settling. Mais de uma regra pode ativar no mesmo passo, portanto as contagens de ativações se sobrepõem. Todos os oito rótulos de regra foram efetivamente ativados no conjunto das trajetórias.

O recálculo do centroide amostrado usou pesos por nó e `math.fsum`, em vez do laço por segmentos do executor. O maior desvio de pertinências/regras/área/momento/saída foi **5,33×10⁻¹⁵**; o recálculo dos encoders ficou abaixo de **5,56×10⁻¹⁷**. Esses erros aritméticos estão abaixo de `1e−9`, sem significar essa precisão no robô físico.

A cobertura foi verificada em 1.004 entradas lineares e 1.005 angulares, incluindo os vértices das funções. Não houve domínio sem ativação ou saída fora dos limites; clipping, monotonicidade linear amostrada, sinal angular e simetria passaram. A diferença máxima de simetria angular foi **1,67×10⁻¹⁶ rad/s**. As funções têm saída linear efetiva de **0,02 a 0,130001 m/s** e angular até **±0,653040 rad/s**, embora os limites permitidos sejam 0,15 e ±0,8. A velocidade linear positiva em distância zero é anulada pelo estado de chegada.

## Discretização do centroide

O motor de inferência integra `μ` e `u·μ` por trapézios, com passos de **0,0005 m/s** e **0,004 rad/s**. Isso é uma aproximação, diferente de integrar exatamente o momento da curva `μ` linear por partes.

A auditoria construiu uma referência analítica independente: acrescentou os vértices, pontos de corte por ativação e interseções dos consequentes agregados, e integrou área e primeiro momento de cada segmento. Nas entradas efetivamente observadas, a maior diferença entre a quadratura usada e essa referência foi **3,635×10⁻⁶ m/s** no canal linear e **3,357×10⁻⁵ rad/s** no angular. Esses valores são erro de discretização, separados do recálculo aritmético acima.

Um diagnóstico estático com malha de saída quatro vezes mais fina, em 106/105 entradas lineares/angulares escolhidas deterministicamente, reduziu os máximos observados nesse subconjunto para **9,48×10⁻⁸ m/s** e **1,26×10⁻⁶ rad/s**. Não foi executada outra navegação nem substituída a malha dos ensaios. Essa análise numérica não prova estabilidade ou precisão física universal.

## Comparação descritiva com o PID preservado

Os três casos cumpriram `ρ≤0,035 m` por pelo menos 0,5 s, erro físico final `≤0,08 m` e parada estável. O erro final Fuzzy ficou em **2,80–2,84 cm**; o maior desvio XY odom/truth observado em qualquer caso Fuzzy foi **0,003006 m**. A maior velocidade aplicada de roda foi **4,647542 rad/s**, abaixo do limite do modelo de 6,67 rad/s.

| Alvo | Tempo PID | Tempo Fuzzy | Erro físico PID | Erro físico Fuzzy | Percurso PID / Fuzzy |
|---|---:|---:|---:|---:|---:|
| Reta `(1,2;0)` | 9,30 s | 11,52 s | 0,028112 m | 0,027992 m | 1,171889 / 1,172008 m |
| Diagonal `(1,2;1)` | 12,60 s | 15,54 s | 0,026767 m | 0,028373 m | 1,535788 / 1,534130 m |
| Atrás `(-0,8;-0,6)` | 11,40 s | 14,32 s | 0,027274 m | 0,028331 m | 0,973264 / 0,972188 m |

O tempo vai do stamp do primeiro cálculo de controle ao último `/clock` recebido no evento terminal; inclui settling e exclui aquecimento. O relatório JSON também conserva os erros em odom. A comparação confere as condições comuns e recalcula ambos os percursos a partir da truth alinhada à origem dos encoders.

**Nesta configuração**, o Fuzzy demorou **2,22/2,94/2,92 s a mais**. Seu centroide máximo linear é aproximadamente 0,13 m/s, enquanto o PID alcança 0,15 m/s; a diferença de tempo não deve ser tratada como propriedade universal dos algoritmos. Os erros finais são próximos e passam nos mesmos critérios, mas não são iguais.

As correções de rumo também aumentaram. A soma de `|wrap(Δyaw_truth)|` foi **1,283686 rad** no Fuzzy diagonal contra **0,723221 rad** no PID, e **2,924680 contra 2,526068 rad** no alvo atrás. Os registros e a figura de rumo mostram alternância recorrente de correções angulares após o alinhamento no Fuzzy. Isso é uma limitação desta sintonia; **não se afirma que ela é mais suave**. Variação total de yaw quantifica giro acumulado, não mede isoladamente conforto, jerk ou eficiência energética. Uma execução por caso não permite concluir superioridade estatística.

## Falhas, relógios e parada física

A perda de odometria foi injetada no consumidor quando a mensagem tinha stamp **3,08 s**, enquanto o último `/clock` recebido ainda marcava **3,06 s**. Ambos estão preservados. O watchdog disparou pelo relógio monotônico com idade avaliada de **0,519565 s**, e a publicação de zero ocorreu **0,520410 s** após a última recepção aceita. O publisher continuou ativo e os dados foram registrados; não foi uma interrupção física de rede.

O timeout encerrou a missão exatamente 2 s após a primeira odometria recebida. O caso NaN modificou uma única cópia local de x; a mensagem ROS original finita foi preservada. A linha foi rejeitada, o estado `INVALID_ODOM` apareceu e o comando zero foi publicado **3,142 ms** após a injeção. O log permaneceu JSON estrito, representando o não finito pela string `"NaN"`. Essa regressão exercitou a correção do caminho de validação/registro da nova implementação, sem modificar o baseline PID nem testar todas as formas possíveis de corrupção na rede.

| Caso de falha | `/clock` recebido no terminal | Zero aplicado no driver | Início da primeira janela estável de 0,5 s | Percurso após a referência terminal |
|---|---:|---:|---:|---:|
| Perda de odometria | 3,56 s | 3,78 s (+0,22) | 3,82 s (+0,26) | 0,028716 m |
| Timeout | 2,10 s | 2,30 s (+0,20) | 2,34 s (+0,24) | 0,026116 m |
| NaN local | 3,10 s | 3,28 s (+0,18) | 3,32 s (+0,22) | 0,023516 m |

A tabela usa o **último `/clock` recebido**, não o instante exato da decisão no simulador. Pode incluir transporte/agendamento além da desaceleração. A janela física exige simultaneamente norma XY da velocidade menor que 0,005 m/s e módulo de yaw rate menor que 0,005 rad/s, com amostras nativas de 20 ms. Nas três chegadas o robô já estava parado no settling quando surgiu o terminal; isso não demonstra frenagem instantânea.

## Alcance do parecer

Foram testados seis cenários determinísticos em piso livre, com realimentação por odometria e truth separada. Não houve obstáculo, lógica Fuzzy de desvio, controle híbrido, demonstração MATLAB, hardware físico, sintonia ótima, repetição estatística ou prova de estabilidade global. Covariâncias de odometria continuam placeholders zero, sem estimativa de incerteza. Proteções para outros dados inválidos e reset de relógio não foram injetadas nesta rodada.

A auditoria conferiu hashes dos oito PNG/SVG e das fontes usadas pelo plotter; a inspeção visual pertence ao agente principal. Registros nativos preservam também as bordas antes/depois da captura ROS; não há lacunas internas nos registros ROS de encoders dentro do intervalo capturado. Nenhum modelo, código executado, dado bruto ou artefato histórico PID foi alterado por esta auditoria.
