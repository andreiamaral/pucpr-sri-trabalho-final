# Controle de posição PID no TurtleBot3 — 18/10/2026

**A05-1, SRI5 p. 19: executada no TurtleBot3 Burger oficial do Webots R2025a, com ROS 2 Jazzy no Ubuntu 24.04/WSL.** Foram realizados cinco ensaios: três chegadas e duas interrupções. Os cinco cumpriram os critérios prévios na primeira tentativa; os mesmos ganhos foram mantidos em todos.

## Resultado dos três destinos

| Ensaio / alvo XY (m) | Chegada confirmada¹ (s) | Erro final em odom | Erro final observado | Percurso observado |
|---|---:|---:|---:|---:|
| À frente `(1,2; 0,0)` | 9,98 | 2,83 cm | 2,81 cm | 1,172 m |
| Diagonal `(1,2; 1,0)` | 13,30 | 2,75 cm | 2,68 cm | 1,536 m |
| Atrás do robô `(-0,8; -0,6)` | 12,08 | 2,81 cm | 2,73 cm | 0,973 m |

¹ Tempo absoluto do relógio simulado recebido pelo controlador. Inclui inicialização, alinhamento e confirmação da chegada; não é tempo de parede nem tempo contado exclusivamente após iniciar o movimento. Erros e percursos usam o último registro nativo de cada ensaio, após observar a parada.

O controle usa somente a odometria calculada a partir dos encoders das rodas. A posição observada pelo simulador foi alinhada à origem inicial e usada separadamente para avaliar o resultado. As diferenças finais entre odometria e posição observada foram 0,18 mm, 3,07 mm e 3,44 mm, respectivamente. Esses números descrevem este modelo simulado e não uma precisão garantida em equipamento físico.

O critério definido antes da coleta era distância ao alvo em odom ≤ **3,5 cm por 0,5 s**, mantendo comando zero. Em seguida, observou-se a parada por pelo menos mais 1 s; o hold configurado foi 1,2 s. O diagnóstico independente de posição física tinha limite de 8 cm. Na última janela de 0,5 s de todos os casos, a norma da velocidade XY e o módulo da velocidade angular ficaram abaixo de 0,005 m/s e 0,005 rad/s. O alvo define posição XY; não há orientação final obrigatória.

## Como o controlador funciona

```text
alvo XY → erro de distância ρ e erro de rumo α
        → PID de distância + PID de rumo
        → limites / prioridade de giro → cmd_vel → rodas
        ← odometria integrada dos encoders ← sensores das rodas
```

`ρ = hypot(x_alvo − x, y_alvo − y)` e `α = wrap(atan2(y_alvo − y, x_alvo − x) − yaw)`. Para cada canal, `u = Kp·erro + Ki·integral + Kd·derivada_filtrada`. O intervalo `dt` vem de stamps de odometria estritamente crescentes; o primeiro usa o último stamp do aquecimento. O filtro derivativo usa `β = dt/(0,12 + dt)` e `D_f = D_f_anterior + β·(D_bruta − D_f_anterior)`. A primeira derivada é zero e a diferença angular é normalizada.

| Canal | Kp | Ki | Kd | Limite da saída |
|---|---:|---:|---:|---|
| Distância | 0,8 | 0,03 | 0,08 | 0 a 0,15 m/s |
| Rumo | 2,2 | 0,05 | 0,15 | −0,8 a 0,8 rad/s |

Os valores são escolhas desta implementação, não parâmetros prescritos pelo professor. Antes de qualquer ensaio, a velocidade linear proposta de 0,18 m/s foi reduzida para 0,15 m/s: com giro simultâneo, o envelope teórico de velocidade de roda fica em 6,485 rad/s, abaixo dos 6,67 rad/s do modelo. Não houve mudança de ganhos após iniciar a coleta.

A integral é limitada em ±1 unidade de erro·s e não acumula quando empurraria uma saída ainda mais para a saturação. Durante o alinhamento, a integral linear fica congelada e `v=0`. O giro prioritário entra com `|α|>0,55 rad` e libera o avanço com `|α|<0,20 rad`; a diferença entre os limiares evita alternância rápida. Ao chegar, os estados do PID são zerados. Para o alvo traseiro, houve giro inicial e avanço posterior, com 2,526 rad de variação angular absoluta observada no trajeto.

No ensaio diagonal, os termos integral e derivativo foram efetivamente não nulos nos dois canais. A integral linear só começa a crescer quando deixa de empurrar uma saída saturada; a derivada é predominantemente negativa durante a aproximação, reduzindo o comando quando o erro diminui. O caso em linha reta não exige correção angular, por isso seus termos angulares são zero. Nos ensaios curtos de interrupção, a integral linear ficou congelada pela saturação. Isso não invalida o PID: é o comportamento previsto pelo anti-windup.

## Parada por interrupção

| Ensaio | Interrupção injetada | Resultado observado |
|---|---|---|
| Perda de odometria | O controlador passou a descartar mensagens após 3 s desde a primeira odom recebida; o publisher continuou ativo. | `ODOM_STALE`; já havia 0,332 m de deslocamento. Zero publicado 0,514 s de parede após a última odom aceita. |
| Tempo de missão excedido | Alvo `(3; 0)` m e prazo de 2 s desde a primeira odom recebida. | `TIMEOUT` em t=2,08 s do relógio simulado recebido; percurso final 0,204 m, sem declarar chegada. |

O watchdog de odometria disparou pelo relógio monotônico de parede nesta execução. O timeout de missão usa tempo simulado. Esses relógios não são subtraídos entre si. Depois dos estados terminais, todos os comandos registrados foram zero e a imobilidade foi verificada pelos dados físicos do simulador. Existe intervalo entre a publicação e o efeito observado; `terminal_clock` registra o último `/clock` recebido pelo controlador, portanto diferenças para os stamps nativos também podem conter atraso de transporte. O detalhamento está na auditoria independente. Não é uma garantia de resposta em tempo real.

| Ensaio | Zero aplicado após referência¹ | Janela estável começa após referência¹ | Percurso após referência¹ |
|---|---:|---:|---:|
| Perda de odometria | 0,22 s | 0,26 s | 3,35 cm |
| Timeout | 0,18 s | 0,22 s | 2,75 cm |

¹ Referência: último `/clock` recebido no evento terminal. A janela estável exige pelo menos 0,5 s abaixo dos limites de velocidade; os registros nativos têm passo de 0,02 s. Esses intervalos incluem diferenças entre recepção ROS e execução nativa, portanto não medem isoladamente a latência mecânica ou de comunicação. Nas três chegadas normais, a parada já estava sendo mantida durante a confirmação anterior ao terminal.

## Evidência e limites

Foram preservadas **2415 amostras nativas de encoders**, **2334 mensagens ROS de odometria recebidas**, das quais **2249 aceitas pelo controlador**, e **1823 etapas de cálculo/chegada**. As janelas nativa e ROS diferem na inicialização e no encerramento; no teste de perda, mensagens recebidas continuam registradas como descartadas. A auditoria documenta essas diferenças. São registros temporais correlacionados de cinco ensaios, não repetições estatísticas independentes.

O resumo do executor aprovou 59 verificações, e uma revisão independente aprovou 160 verificações, recalculando odometria e P/I/D a partir dos registros sem importar o controlador. As figuras foram geradas dos dados preservados e inspecionadas visualmente. Hashes identificam fontes executadas, mundo, configurações e resultados.

O exercício demonstra o funcionamento em um piso plano simulado, sem obstáculos ou ruído de medição injetado. Não demonstra sintonia ótima, superioridade sobre P/PI, estabilidade global, desempenho sob perturbações ou segurança de robô físico. O LiDAR não foi usado nesta prática. Fuzzy, combinação PID/Fuzzy, detecção de objetos e Nav2 continuam pendentes. A execução técnica não comprova envio, nota ou aprovação acadêmica.

A revisão identificou uma limitação fora dos cinco casos ensaiados: uma mensagem com NaN pode causar exceção no logger JSON antes do estado `INVALID_ODOM`. O encerramento tenta publicar zero e há watchdog no driver, mas esse caminho não foi testado. Antes de ampliar os testes para entrada corrompida, corrigir a ordem entre validação, registro e parada; os snapshots desta execução permanecem preservados. Não se declara cobertura de toda falha de entrada.

## Figuras e arquivos

![Trajetórias e erro até o alvo](resultados/trajetorias_e_erros_pid.png)

![Participação de P, I e D](resultados/componentes_pid.png)

![Comandos e parada observada](resultados/paradas_pid.png)

- [Método e critérios prévios](METODO_E_CRITERIOS.md): enunciado, fundamentos e parâmetros.
- [Execução e reprodução](README_EXECUCAO.md): ambiente, comandos, fontes e tentativas.
- [Auditoria independente](AUDITORIA_INDEPENDENTE.md) e [resultado estruturado](AUDITORIA_INDEPENDENTE.json).
- [Resumo dos cinco cenários](resultados/summary.json), [protocolo prévio](resultados/predeclared_protocol.json) e [seleção de registros](resultados/selected_runs.json).
- `resultados/<cenário>/telemetry.csv` e `trajectory.csv`: tabelas para análise; JSONL em `attempts/` preserva os dados completos.
- `scripts/`: controlador, adaptador de encoders, execução e exportação. `assets/`: modelo e fontes preservadas. `fontes/`: páginas da aula e exemplo original.
- [Fontes das figuras e hashes](plot_manifest.json); PNG para consulta e SVG para exportação.

O exemplo `PID_turtlebot.py` do professor usa turtlesim e não o modelo TurtleBot3; tem P linear e integral angular desativada. Foi preservado sem alterações. Esta prática adapta o exercício ao modelo Burger com PID completo e registro dos termos.

## Continuidade

**7 práticas executadas tecnicamente; 4 pendentes.** Próxima: A05-2, controle de posição Fuzzy. Os mesmos alvos e critérios podem servir como base para comparação, desde que diferenças de implementação sejam documentadas. Também faltam A05-3 (PID/Fuzzy com obstáculos), A06-1 (detecção de objetos) e A07-1 (Nav2). Esta atualização sucede os estados históricos anteriores preservados nas notas.
