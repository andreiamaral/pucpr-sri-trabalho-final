# Controle Fuzzy no TurtleBot3 e comparação com PID — 18/10/2026

**A05-2 executada em 18/10/2026 no TurtleBot3 Burger oficial do Webots R2025a, com ROS 2 Jazzy.** O Fuzzy alcançou os três destinos e parou nos testes de perda de odometria, timeout e entrada NaN. Os seis ensaios passaram na primeira tentativa; nenhuma regra foi alterada após iniciar a coleta.

## Isto corresponde à aula e às atividades do professor?

**Sim, esta rodada corresponde ao item 2 da página 19 de SRI5.** O enunciado apresenta, nesta ordem:

1. Navegar com TurtleBot3 até uma posição desejada usando PID — registrado na prática anterior.
2. Fazer a mesma tarefa com Fuzzy — executado nesta prática.
3. Combinar PID para posição e Fuzzy para desvio de obstáculos, alternando por distância LiDAR — próxima atividade, ainda pendente.

Há uma distinção importante: **a página 18 propõe uma aplicação Fuzzy em MATLAB; essa demonstração não foi executada aqui**. O item 2 da página 19 não fixa linguagem nem simulador, e o material entregue inclui exemplos Python/turtlesim. Adaptamos a atividade ao TurtleBot3 com Python/ROS 2/Webots. Isso é uma execução técnica documentada; não comprova que o professor aprovou a adaptação, recebeu a atividade ou atribuiu nota.

Os três destinos, parâmetros de pertinência, limites, tolerâncias e testes de falha são escolhas de implementação e validação. Não são novas obrigações atribuídas ao professor. A comparação com PID foi solicitada por Andrei. Os originais da aula foram preservados e estão copiados no pacote, junto da análise de método.

## Comparação com o PID já executado

| Destino XY (m) | Tempo PID | Tempo Fuzzy | Erro final PID | Erro final Fuzzy |
|---|---:|---:|---:|---:|
| À frente `(1,2; 0,0)` | 9,30 s | 11,52 s | 2,81 cm | 2,80 cm |
| Diagonal `(1,2; 1,0)` | 12,60 s | 15,54 s | 2,68 cm | 2,84 cm |
| Atrás do robô `(-0,8; -0,6)` | 11,40 s | 14,32 s | 2,73 cm | 2,83 cm |

O tempo vai do primeiro cálculo de controle ao evento terminal, em tempo simulado, incluindo a confirmação de chegada de pelo menos 0,5 s e excluindo o aquecimento inicial. A referência do terminal é o último `/clock` recebido. Não é tempo de processamento de CPU ou de parede. O erro final é a distância XY ao alvo observada pelo simulador após a parada, alinhada à origem inicial de odom. O alvo não exige orientação final.

Os três casos usaram o mesmo modelo, piso livre de obstáculos, seed 199, passo nativo de 20 ms, encoders, calibração, metas, limites e critérios. O PID histórico foi preservado: as cópias dos três registros de chegada em `baseline_pid/` foram verificadas por hash e usadas para recalcular a comparação. O PID não foi repetido nem teve ganhos alterados para esta comparação.

**Nesta configuração, o Fuzzy demorou de 2,22 a 2,94 s a mais.** Os erros finais de ambos ficaram próximos de 3 cm. As regras Fuzzy escolhidas geram velocidade linear máxima de aproximadamente 0,130 m/s e angular de 0,653 rad/s, mesmo com limites externos de 0,15 m/s e 0,8 rad/s. O PID chegou a comandar esses limites externos. Essa diferença de velocidade efetiva ajuda a interpretar os tempos; não se deve atribuir todo o resultado à família de controle.

| Ensaio | Percurso PID / Fuzzy (m) | Giro acumulado PID / Fuzzy (rad) |
|---|---:|---:|
| À frente | 1,172 / 1,172 | 0,00008 / 0,00008 |
| Diagonal | 1,536 / 1,534 | 0,72322 / 1,28369 |
| Atrás do robô | 0,973 / 0,972 | 2,52607 / 2,92468 |

“Giro acumulado” é a soma dos módulos das mudanças de yaw nativo entre amostras; inclui o giro necessário e correções em sentidos opostos. O Fuzzy apresentou oscilações recorrentes de pequena amplitude no erro de rumo após o alinhamento, com alternância no comando angular nos casos diagonal e traseiro. Esses comportamentos foram preservados e mostrados no gráfico, sem retunar o controlador para esconder o resultado. O percurso ligeiramente menor em alguns casos também pode refletir pontos finais diferentes dentro da tolerância; não demonstra melhor planejamento.

É uma comparação **descritiva de uma execução por controlador e destino**. Não demonstra superioridade estatística, sintonia ótima, estabilidade global, menor gasto energético ou suavidade superior de qualquer método. Uma próxima investigação pode ajustar as funções próximas de erro angular zero e repetir os ensaios como uma nova versão, preservando esta base.

## Como o Fuzzy controla o robô

```text
alvo XY + odometria dos encoders
    → distância ρ e erro de rumo α
    → funções de pertinência → regras Mamdani → centroide
    → comando de velocidade linear e angular
    → prioridade de giro / confirmação de chegada → rodas
```

Foram implementados dois sistemas de uma entrada e uma saída: distância→velocidade linear e erro de rumo→velocidade angular. Há três regras lineares e cinco angulares. Usam implicação por mínimo, agregação por máximo e centroide numérico. Não há parcelas P/I/D ocultas nem fallback proporcional. O código roda com a biblioteca padrão de Python; não exige instalar scikit-fuzzy para executar esta implementação.

| Entrada | Consequência |
|---|---|
| Distância muito perto / perto / longe | Velocidade linear lenta / média / rápida |
| Erro angular negativo grande / negativo | Giro negativo rápido / lento |
| Erro angular zero | Giro centrado em zero |
| Erro angular positivo / positivo grande | Giro positivo lento / rápido |

Os universos de entrada são `[0;4] m` e `[-π;π] rad`. As saídas usam 301 pontos entre 0 e 0,15 m/s, e 401 entre −0,8 e 0,8 rad/s. A área e o primeiro momento são aproximados pela regra dos trapézios, retornando `momento/área`; isso aproxima o centroide contínuo e foi comparado numericamente com integração por segmentos e malha mais fina na auditoria. Os vértices completos, resoluções e sinais estão no método e no protocolo prévio.

O material integrado `Fuzzy_turtlebot.py` usa P linear e Fuzzy angular no turtlesim; os módulos linear e angular foram usados como referência conceitual. Aqui ambos os canais usam Fuzzy. A regra ilustrativa 3 da página 16 tem sinal oposto ao erro desejado−atual da página 12; adotamos sinal positivo→giro positivo, coerente com o exemplo angular e os eixos ROS. A divergência e a adaptação estão registradas, sem editar os originais.

A inferência é estática e não acumula integral ou derivada. O estado externo impede avanço quando `|α|>0,55 rad` e libera quando `|α|<0,20 rad`. O termo linear lento tem centroide positivo até em distância zero, por isso o estado de chegada impõe comando zero antes de usar essa saída. A chegada exige `ρ≤0,035 m` em odom por pelo menos 0,5 s; segue hold de 1,2 s. O diagnóstico físico definido antes dos testes exige erro final ≤0,08 m. Esses critérios foram cumpridos nos três destinos.

A odometria usa sensores de roda com raio 0,033 m, separação nominal 0,16 m e separação efetiva 0,17792 m. A posição nativa do simulador é usada somente para avaliação; não corrige a odometria nem fornece a entrada do controlador. O LiDAR permanece desativado, pois desvio de obstáculos pertence ao próximo item.

## Interrupções e parada física

A perda de odometria foi injetada no consumidor após 3 s: o publisher continuou ativo, e as mensagens recebidas foram preservadas com o motivo de descarte. Já havia 0,283 m de deslocamento. O watchdog monotônico publicou zero 0,520 s após a última odometria aceita. O timeout interrompeu uma missão de 2 s para alvo `(3;0)` m, sem declarar chegada.

O sexto caso foi um teste adicional de regressão: inseriu NaN em uma cópia local da coordenada x após movimento, preservando a mensagem ROS original. A nova implementação validou a entrada, chegou a `INVALID_ODOM`, publicou zero e registrou a ocorrência como string JSON válida. A publicação ocorreu 3,14 ms após a injeção registrada, no relógio monotônico. **Esse número não é tempo até imobilidade.** A correção foi feita somente no controlador novo; o snapshot PID original continua preservado. O teste não demonstra tratamento de toda possível corrupção ou falha de rede.

| Interrupção | Terminal | Até zero aplicado¹ | Até início da janela estável¹ | Percurso após referência¹ |
|---|---|---:|---:|---:|
| Perda de odometria | `ODOM_STALE` | 0,22 s | 0,26 s | 2,87 cm |
| Timeout | `TIMEOUT` | 0,20 s | 0,24 s | 2,61 cm |
| Entrada NaN | `INVALID_ODOM` | 0,18 s | 0,22 s | 2,35 cm |

¹ Referência: último `/clock` recebido no terminal, comparado aos carimbos nativos do driver. Esses intervalos incluem diferenças de entrega/agendamento e dinâmica do robô; não medem isoladamente frenagem mecânica. A janela física estável exige por 0,5 s velocidade XY abaixo de 0,005 m/s e módulo de yaw abaixo de 0,005 rad/s. Passo nativo de 20 ms. Nas três chegadas, a parada já ocorria durante a confirmação anterior ao terminal. As três interrupções tiveram comandos zero posteriores e parada observada.

## Evidência, reprodução e limites

O executor aprovou **78 verificações** e a auditoria independente aprovou **214 verificações**. Foram preservadas 3052 amostras nativas de encoders, 2950 mensagens ROS de odometria recebidas (2864 aceitas) e 2341 etapas de controle/chegada. Os registros ROS e nativos têm bordas diferentes de captura; a auditoria confere essas diferenças e não preenche lacunas com dados fabricados.

O pacote contém regras, pertinências, ativações por etapa, área/momento, comandos, configurações, fontes executadas, mundo, registros nativos, CSVs, comparação reproduzível e hashes. Quatro figuras estão em PNG e SVG e foram inspecionadas visualmente. Os testes são de piso plano simulado, sem obstáculos, perturbações externas ou ruído de encoders injetado. Não validam hardware físico nem todas as falhas possíveis. A covariância da odometria continua sem estimativa estatística; os zeros publicados não significam precisão perfeita.

**Estado do inventário: 8 das 11 práticas executadas tecnicamente, 3 pendentes.** Permanecem A05-3 (PID/Fuzzy com obstáculos), A06-1 (detecção de objetos) e A07-1 (Nav2). A proposta MATLAB da página 18, fora dessa contagem do inventário, permanece identificada como não reproduzida. A próxima prática do enunciado é A05-3.

## Figuras

![comparacao pid fuzzy](resultados/comparacao_pid_fuzzy.png)

![comparacao correcao rumo](resultados/comparacao_correcao_rumo.png)

![funcoes e respostas fuzzy](resultados/funcoes_e_respostas_fuzzy.png)

![paradas fuzzy](resultados/paradas_fuzzy.png)

## Onde conferir e reproduzir

- [Enunciado da página 19](fontes/SRI5-pagina-019.png) e [proposta MATLAB da página 18](fontes/SRI5-pagina-018.png).
- [Método, funções e critérios](METODO_E_CRITERIOS.md) e [protocolo prévio](resultados/predeclared_protocol.json).
- [Execução, ambiente e comandos de reprodução](README_EXECUCAO.md).
- [Resultados dos seis casos](resultados/summary.json) e [comparação estruturada PID/Fuzzy](resultados/comparacao_pid_fuzzy.json).
- [Auditoria independente](AUDITORIA_INDEPENDENTE.md) e [dados da auditoria](AUDITORIA_INDEPENDENTE.json).
- [Baseline PID preservado](baseline_pid/README.md) e [manifesto das fontes dos gráficos](plot_manifest.json).
- `scripts/`: implementação e execução; `attempts/`: registros completos e snapshots; `resultados/<cenário>/`: CSVs e resumos; `fontes/`: material da aula preservado.

Para conferir os dados sem simular novamente, use `python audit_fuzzy.py`. Os comandos para nova simulação intencional estão no registro de execução; preservam as tentativas existentes e atualizam a seleção, portanto constituem uma nova rodada de evidência.
