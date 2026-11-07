# Controle híbrido PID/Fuzzy com LiDAR no TurtleBot3 — 18/10/2026

**A05-3 executada no TurtleBot3 Burger do Webots R2025a com ROS 2 Jazzy.** O controlador híbrido chegou ao alvo nos três cenários nominais. Nos dois cenários com obstáculos, alternou de PID para Fuzzy e voltou ao PID; os testes de perda de LiDAR, perda de odometria e tempo limite terminaram com parada observada.

## Relação com a aula

Esta prática corresponde ao **item 3 da página 19 de SRI5**: PID para controle de posição, Fuzzy para desvio de obstáculos e alternância conforme a distância identificada pelo LiDAR. As funções Fuzzy, ganhos, limiares, obstáculos, alvo e testes são escolhas documentadas da implementação. A execução usa Python/ROS 2/Webots. A demonstração MATLAB da página 18 continua não reproduzida; execução técnica não comprova entrega ou aprovação acadêmica.

## Resultados medidos

| Cenário | Tempo até chegada | Erro final observado | Percurso | Menor folga conservadora | Trocas PID/Fuzzy |
|---|---:|---:|---:|---:|---:|
| Livre | 17,34 s | 3,32 cm | 2,367 m | Sem obstáculos | 0 |
| Desvio à esquerda | 37,44 s | 3,44 cm | 3,417 m | 8,39 cm | 2 |
| Desvio à direita | 37,64 s | 3,49 cm | 3,427 m | 9,02 cm | 2 |

O alvo nominal é `(2,4; 0) m` no referencial inicial de odometria. O tempo medido vai do primeiro cálculo de controle ao último `/clock` recebido no evento de chegada, incluindo a confirmação dentro da tolerância. O erro final usa a posição observada no simulador após a parada, alinhada ao início de odom. O alvo não exige orientação final.

A folga conservadora é a distância entre cada caixa de obstáculo e uma envoltória circular de raio 0,12 m em torno da base. É diferente da leitura do LiDAR. Sua validade para a geometria e inclinação observadas e os contatos físicos estão conferidos na auditoria. Os resultados se limitam aos cenários ensaiados e às poses amostradas a cada 20 ms; uma execução por cenário não sustenta superioridade estatística ou segurança universal.

## Como o controle foi implementado

```text
encoders → odometria → distância e direção da meta → PID
LiDAR → setores + corredor até a meta → decisão de modo
obstáculo no caminho → Fuzzy → desvio → caminho livre → PID
chegada ou falha de dados → comando zero → observação da parada
```

O PID usa ganhos lineares `(Kp, Ki, Kd)=(0,8; 0,03; 0,08)` e angulares `(2,2; 0,05; 0,15)`, com derivada filtrada, anti-windup e limites de 0,15 m/s e ±0,8 rad/s. O avanço é bloqueado durante alinhamento importante de rumo. Os estados internos dos PID são reinicializados ao mudar de modo, impedindo acumulação de integral e reutilização da derivada da fase anterior.

O desvio entra quando a distância frontal fica abaixo de 0,65 m **e** o corredor para a meta está bloqueado; distância frontal abaixo de 0,28 m também aciona emergência. O lado de desvio é escolhido pela maior abertura lateral e permanece fixo naquela manobra. O corredor usa pontos realmente medidos pelo LiDAR, transformados para a base com a extrínseca do sensor, e meia largura de 0,20 m. Não recebe a geometria conhecida do mundo.

O retorno ao PID exige frontal acima de 0,85 m, corredor até o alvo livre por 0,4 s e pelo menos 0,6 s em desvio. A distinção entre limiar de entrada e saída e a persistência reduzem trocas imediatas quando uma leitura oscila perto do limite. Não há sequência de poses de contorno programada.

O Fuzzy é Mamdani, com implicação por mínimo, agregação por máximo e centroide numérico. As entradas são distância frontal e distância lateral do lado do obstáculo; há quatro regras por saída. Distância frontal bloqueada pede velocidade lenta e giro para afastar. Quando a frente está livre, o comportamento lateral afasta se perto, acompanha se na faixa ideal e aproxima suavemente se longe. As funções completas, ativações e saídas por etapa estão preservadas. O comando angular local é multiplicado pelo sinal de desvio escolhido. Em emergência, um comando explícito de giro no lugar substitui a saída Fuzzy e é registrado como tal.

O LiDAR simulado fornece 360 raios a cada 100 ms, com ruído desativado nesta prática. O sensor fica em `(-0,03; 0; 0,173) m` na base. O incremento angular negativo é respeitado. Retornos finitos válidos geram pontos; ausência de retorno (+Inf) usa o alcance máximo na estatística do setor, sem criar um ponto. NaN e valores fora da faixa são descartados; um setor com menos de metade dos raios esperados válidos invalida o scan. Isso não garante percepção correta com oclusões ou falhas parciais. O controle usa odometria integrada dos sensores de roda, com raio 0,033 m e separação efetiva 0,17792 m. A pose exata e os contatos do simulador são usados somente na avaliação.

## Falhas e término

| Ensaio | Motivo de término | Resultado |
|---|---|---|
| Perda do LiDAR | `SCAN_STALE` | Comando zero e parada física conferidos |
| Perda de odometria | `ODOM_STALE` | Comando zero e parada física conferidos |
| Tempo limite | `TIMEOUT` | Comando zero e parada física conferidos |

Os testes interrompem o consumo dos dados no controlador após movimento, mantendo a publicação e a observação ativas. Os limites de idade são 0,35 s para LiDAR e 0,5 s para odometria, com relógios monotônico e simulado tratados separadamente. O timeout nominal é 90 s; o teste dirigido limita a missão a 2 s. A chegada exige distância em odom ≤3,5 cm por pelo menos 0,5 s, seguida de hold de parada de 1,2 s. Comando zero, sua aplicação nas rodas e imobilidade observada são eventos distintos.

## Registro e limites

Código, mundo, configurações, sensores brutos, odometria, termos PID, inferência Fuzzy, transições, contatos e tentativas estão preservados. Três figuras em PNG/SVG mostram trajetórias, percepção/trocas e paradas. A auditoria independente recalcula os pontos principais a partir dos registros. Não houve ensaio em hardware, ruído de sensor, obstáculos móveis, navegação global ou validação de becos sem saída. Covariância zero da mensagem de odometria é um campo não estimado, não precisão perfeita.

**Inventário atual: 9 das 11 práticas executadas tecnicamente; 2 pendentes** — A06-1, detecção de objetos, e A07-1, Nav2. A proposta MATLAB da página 18 de SRI5 permanece não realizada e fora dessa contagem. Os registros anteriores são mantidos como histórico.

## Achados desta execução

Os seis cenários terminaram na primeira tentativa, com as mesmas regras e ganhos; não houve ajuste de parâmetros após observar os resultados. Nos desvios, cada execução teve exatamente duas trocas de modo: PID→AVOID→PID. O robô percorreu aproximadamente 1,17 m à esquerda e 1,18 m à direita enquanto o Fuzzy controlava o desvio. Nenhum contato foi associado às caixas dos obstáculos pela classificação geométrica dos pontos brutos de contato. Contatos com o piso foram registrados normalmente.

A folga mínima além do círculo conservador foi 8,39 cm no desvio à esquerda e 9,02 cm à direita, acima do critério prévio de 3 cm. O modo de emergência foi implementado, mas **não foi acionado nestes ensaios**; seu comportamento não deve ser apresentado como validado por um teste dinâmico. As quatro regras de cada saída Fuzzy tiveram ativação nos desvios.

O desvio aumenta temporariamente a distância até a meta. Isso aparece no gráfico e é esperado nesta estratégia: a prioridade passa a ser contornar o obstáculo antes de retomar a aproximação. Os cenários espelhados tiveram resultados próximos, mas não idênticos; os registros preservam essa diferença. Não foi feita comparação com PID puro diante dos obstáculos, nem alegação de caminho ótimo.

Os scans são instantâneos e não foram compensados para o movimento entre sua aquisição e a odometria mais recente. Essa diferença chegou a 0,10 s nos percursos nominais e a 0,32 s no teste de perda de LiDAR antes da parada. Essa aproximação é uma limitação do controlador implementado. Os registros ROS encerram antes dos registros nativos, deixando algumas aquisições finais fora da captura ROS; a auditoria localizou a diferença na cauda, sem inventar amostras ou ocultar perdas.

No teste de perda do LiDAR, a primeira publicação de zero ocorreu aproximadamente 0,359 s após receber a última varredura aceita; na perda de odometria, aproximadamente 0,520 s após a última odometria aceita. Nos três testes de interrupção, a aplicação de zero ocorreu 0,02 s depois do último clock recebido no terminal, e a janela física estável começou 0,06 s depois dessa referência. O percurso adicional observado foi aproximadamente 3,51 mm. Esses intervalos incluem entrega/agendamento e não medem isoladamente a frenagem mecânica.

A janela física de parada exige, por 0,5 s, velocidade XY inferior a 0,005 m/s e módulo da velocidade angular inferior a 0,005 rad/s. Nas chegadas, a confirmação já estava ocorrendo com o robô parado. Todos os resultados são de piso plano simulado, com sensor sem ruído e obstáculos estáticos.

## Figuras

![trajetorias hibridas](resultados/trajetorias_hibridas.png)

![percepcao e estados](resultados/percepcao_e_estados.png)

![paradas hibridas](resultados/paradas_hibridas.png)

## Fontes e reprodução

- [Enunciado — SRI5, página 19](fontes/SRI5-pagina-019.png).
- [Método e critérios](METODO_E_CRITERIOS.md), [protocolo](resultados/predeclared_protocol.json) e [registro de execução](README_EXECUCAO.md).
- [Resultados](resultados/summary.json), [auditoria independente](AUDITORIA_INDEPENDENTE.md) e [dados da auditoria](AUDITORIA_INDEPENDENTE.json).
- [Código dos gráficos](plot_hibrido.py) e [manifesto das fontes e figuras](plot_manifest.json).
- `scripts/`: código; `attempts/`: todas as tentativas e snapshots; `resultados/selected_runs.json`: seleção analisada; `fontes/`: material original preservado.

Os comandos de reprodução estão no registro de execução. Uma nova simulação deve ser registrada como nova rodada, preservando esta evidência.
