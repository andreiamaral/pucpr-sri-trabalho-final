# A05-1 — auditoria independente do PID no TurtleBot3

**Parecer: aprovado tecnicamente no escopo ensaiado, com 160 de 160 verificações satisfeitas.** Os cinco ensaios da [seleção final](resultados/selected_runs.json) concluíram na primeira tentativa, sem mudança de ganhos entre os casos. Três chegaram ao alvo; os outros dois encerraram por perda de odometria e por timeout, como previsto. Esta aprovação cobre A05-1, sem executar Fuzzy ou o controle híbrido de A05-2/A05-3.

O [script independente](audit_pid.py) pode ser executado com `python audit_pid.py` nesta pasta. Usa apenas a biblioteca padrão, não importa o controlador e não inicia ROS ou Webots. O [JSON completo](AUDITORIA_INDEPENDENTE.json) contém `all_passed=true`, `check_count=160`, `failed_count=0`, métricas, diagnósticos e **199 hashes de fontes e figuras**. `audit_run.log` corresponde à última execução completa. A conferência inclui os hashes dos dados consumidos pelo plotter e das seis figuras PNG/SVG; a inspeção visual foi feita pelo agente principal.

## O que foi conferido

O [método e os critérios prévios](METODO_E_CRITERIOS.md) vinculam a execução às páginas 7–12 e 19 de SRI5, preservadas em `fontes/`. O protocolo antecede todas as execuções. Os três alvos XY, ganhos, limites, confirmação de chegada e critérios físicos foram escolhidos antes da coleta; não são números impostos pelo professor.

O modelo é o TurtleBot3 Burger oficial do Webots, com rodas efetivamente acionadas e encoders nativos. A odometria é integrada dos deslocamentos das rodas; truth do simulador é usada somente para avaliação. O mundo é livre, com piso, e o LiDAR fica desativado nesta prática. A chegada especifica posição XY, sem orientação final prescrita.

Recalculei a integração diferencial por arco com a identidade de ponto médio e `sinc`, independente da expressão local do adaptador. Conferi todas as mensagens de odometria e TF registradas, a associação de cada etapa do PID à odometria aceita e ao relógio, os erros `ρ`/`α`, o intervalo medido, a derivada angular normalizada, o filtro, a integral candidata, o anti-windup, a saturação, a histerese e os comandos publicados. A recorrência alternativa do filtro foi `(τ·D_anterior + dt·D_bruta)/(τ+dt)`.

| Registro | Quantidade |
|---|---:|
| Amostras nativas de encoders e de truth, cada | 2.415 |
| Mensagens de odometria recebidas | 2.334 |
| Etapas registradas de controle/settling | 1.823 |
| Publicações de comando, incluindo espera e hold | 3.136 |

As etapas são 454/620/563/118/68 para reta, diagonal, alvo atrás, perda de odometria e timeout. Houve 25 amostras de settling em cada chegada, cobrindo **0,5 s**; o número de amostras varia com o agendamento, por isso o critério é duração, não contagem fixa.

Os registros ROS são subconjuntos dos registros nativos: faltam 3 ou 4 amostras antes da primeira recepção e 12–15 amostras depois de o controlador encerrar sua captura. Os arquivos nativos continuam até a limpeza do driver. **Não há lacunas internas nos registros ROS de encoders durante seu intervalo de captura**, nem evidência de dados inventados para preencher essas bordas. A auditoria conserva os timestamps ausentes, separados em início/fim.

O maior desvio no recálculo P/I/D foi **1,12×10⁻¹⁴**, e o da odometria/integração foi **2,23×10⁻¹⁶**, abaixo da tolerância numérica `1e−9`. Essas comparações sobre os mesmos dados não são uma medida de precisão física. As contribuições máximas absolutas I/D foram, respectivamente, **0,005662/0,012050** no canal linear e **0,008110/0,109302** no angular. Portanto I e D não ficaram apenas nominalmente habilitados; participaram dos comandos. No caso reto, o canal angular permaneceu zero, coerente com o erro de rumo nulo.

## Chegada aos três alvos

| Cenário / alvo no odom (m) | Erro final odom | Erro final truth alinhada | Percurso físico | Tempo do primeiro PID ao terminal |
|---|---:|---:|---:|---:|
| Reta `(1,2; 0)` | 0,028265 m | 0,028112 m | 1,171889 m | 9,30 s |
| Diagonal `(1,2; 1)` | 0,027512 m | 0,026767 m | 1,535788 m | 12,60 s |
| Atrás `(-0,8; -0,6)` | 0,028061 m | 0,027274 m | 0,973264 m | 11,40 s |

Os tempos acima incluem a confirmação final de 0,5 s. Os eventos terminais ocorreram nos tempos simulados absolutos 9,98/13,30/12,08 s, após aquecimento inicial. Todos cumpriram `ρ≤0,035 m` sustentado e o diagnóstico prévio de erro físico final `≤0,08 m`. A posição truth foi alinhada à origem do primeiro par válido de encoders; não realimentou o PID. O maior desvio XY odom/truth ao longo de qualquer ensaio foi **0,003445 m**.

Os mesmos ganhos foram usados em todos os casos: linear `(0,8; 0,03; 0,08)` e angular `(2,2; 0,05; 0,15)`, filtro `τ=0,12 s`, limites `v∈[0;0,15] m/s` e `ω∈[-0,8;0,8] rad/s`. O limite linear foi reduzido de 0,18 para 0,15 **antes da primeira execução**, preservando ganhos, para respeitar o envelope combinado dos motores. A maior velocidade de roda aplicada observada foi **5,271729 rad/s**, abaixo do limite oficial de **6,67 rad/s**; até o extremo teórico do envelope adotado exige apenas 6,484849 rad/s.

## Parada comandada e parada física

No teste de perda, o consumidor passou intencionalmente a rejeitar odometria após 3 s; o publisher e os registros brutos continuaram. Isso demonstra a proteção contra perda de realimentação para o controle, sem simular uma interrupção física de rede. O watchdog disparou por **relógio monotônico de parede** quando a idade avaliada atingiu **0,512980 s**. O primeiro comando zero foi publicado **0,514129 s** após a recepção da última odometria aceita. A diferença entre a idade avaliada, o timestamp do evento e a publicação é registrada, sem misturar bases temporais.

No timeout curto, a missão terminou em `t_sim=2,08 s`, exatamente 2 s após a primeira odometria recebida. Nenhum dos dois casos foi rotulado como chegada. Ambos mantiveram comandos zero durante o estado terminal e apresentaram parada física estável.

| Falha | Último `/clock` recebido no terminal | Primeiro comando zero aplicado no driver | Início da primeira janela física estável de 0,5 s | Percurso após o `/clock` do terminal |
|---|---:|---:|---:|---:|
| Perda de odometria | 3,56 s | 3,78 s (**+0,22 s**) | 3,82 s (**+0,26 s**) | **0,033511 m** |
| Timeout | 2,08 s | 2,26 s (**+0,18 s**) | 2,30 s (**+0,22 s**) | **0,027511 m** |

A referência dessa tabela é o **último `/clock` recebido** quando o evento foi registrado; não equivale ao instante exato do evento no simulador. As diferenças podem incluir entrega/agendamento de mensagens além da dinâmica física. Os dados nativos têm passo de 20 ms. Não se atribui todo esse intervalo à frenagem mecânica nem se promete parada física em 0,5 s a partir da perda.

A janela estável exige simultaneamente `hypot(vx_world,vy_world)<0,005 m/s` e `|wz_world|<0,005 rad/s`, evitando esconder movimento lateral pela projeção longitudinal. Na última janela de 0,5 s de todos os cinco ensaios, os comandos aplicados são zero e esses critérios passam. Nas três chegadas, o robô já estava parado no settling anterior ao terminal; por isso o intervalo medido desde o terminal é zero, não evidência de frenagem instantânea.

## Limites da conclusão

O PID demonstrou chegada e proteção nos cinco casos escolhidos, em simulação de piso plano e ambiente livre. Não houve estudo de estabilidade global, otimização de ganhos, repetição estatística, comparação causal P/PI/PID, ruído artificial de encoders, perturbações, desvio de obstáculos ou teste em robô físico. O limite de truth é um diagnóstico do conjunto odometria/controle; o erro final não deve ser atribuído exclusivamente ao PID.

O código contém verificações para mensagens não finitas, quaternion inválido, carimbos regressivos, `dt` inválido e reset de relógio; esses defeitos não foram injetados nesta coleta. Há uma limitação concreta para dados corrompidos: o log JSON estrito é escrito antes de `finish(INVALID_ODOM)`, portanto uma entrada NaN pode provocar uma exceção de serialização antes desse estado terminal. O caminho de encerramento tenta publicar zero e o driver possui watchdog próprio, mas essa cadeia não foi testada com NaN. Não se declara tratamento controlado e comprovado de toda entrada inválida. Apenas perda de odometria e timeout foram provocados. O filtro, a integral limitada e o anti-windup são coerentes e foram recalculados, mas cinco trajetórias não demonstram sua adequação a todas as condições.

As covariâncias da odometria permanecem placeholders zero, sem estimativa estatística de incerteza. O timer do controlador é de parede; a dinâmica usa carimbos de odometria e `/clock` lido manualmente. A posição final é XY: apontar para uma orientação final específica é outro requisito. Nenhum dado bruto, resultado do executor ou modelo foi alterado pela auditoria, e nenhuma simulação foi repetida para produzi-la.
