# Auditoria independente — A05-3: PID de posição e Fuzzy de desvio

**Parecer: aprovado no escopo dos seis ensaios registrados.** O recálculo passou **242/242 verificações**, sem falhas. O [JSON do parecer](AUDITORIA_INDEPENDENTE.json) preserva métricas, seleção e **356 SHA-256** das fontes consumidas. As verificações são conferências dos mesmos registros, não 242 experimentos independentes.

O [script reproduzível](audit_hibrido.py) usa somente a biblioteca padrão do Python, não importa o controlador/driver/engine do executor e não inicia ROS nem Webots. Para repetir a conferência: `python audit_hibrido.py`. A saída da última execução está em [audit_run.log](audit_run.log). O [método](METODO_E_CRITERIOS.md) e o [protocolo anterior à coleta](resultados/predeclared_protocol.json) distinguem o enunciado dos parâmetros escolhidos.

## Evidência observada

A [seleção final](resultados/selected_runs.json) contém seis primeiras tentativas, com o mesmo controlador, driver, ganhos e regras. Foram conferidos 5.592 registros nativos de encoders e 5.592 de pose/contatos, 5.516 mensagens de odometria recebidas, 1.104 scans recebidos, 4.755 decisões e 6.506 comandos. As decisões incluem 2.790 passos PID, 1.892 passos AVOID e 73 de confirmação da chegada. Todos os dados numéricos JSON foram lidos com rejeição de NaN/Infinity fora de strings.

| Caso | Terminal | Tempo de controle até terminal¹ | Erro final odom | Erro físico final² | Percurso físico | Folga mínima³ |
|---|---|---:|---:|---:|---:|---:|
| Livre | ARRIVED | 17,34 s | 0,03415 m | 0,03318 m | 2,36682 m | Sem obstáculos |
| Desvio à esquerda | ARRIVED | 37,44 s | 0,03314 m | 0,03444 m | 3,41654 m | 0,08391 m |
| Desvio à direita | ARRIVED | 37,64 s | 0,03345 m | 0,03488 m | 3,42677 m | 0,09021 m |
| Perda de LiDAR | SCAN_STALE | 2,66 s | — | Sem chegada exigida | 0,39594 m | Sem obstáculos |
| Perda de odometria | ODOM_STALE | 2,88 s | — | Sem chegada exigida | 0,43194 m | Sem obstáculos |
| Timeout curto | TIMEOUT | 1,40 s | — | Sem chegada exigida | 0,20994 m | Sem obstáculos |

¹ Último `/clock` recebido no terminal menos stamp da primeira decisão; inclui confirmação de chegada, exclui warmup. O timeout de 2 s começa na primeira odometria, por isso sua janela de controle é menor. ² Pose verdadeira XY transformada à origem inicial da odometria, usada apenas para avaliação. ³ Distância assinada ao retângulo do obstáculo menos círculo conservador de raio 0,12 m.

As três chegadas satisfizeram ρ≤0,035 m por pelo menos 0,5 s, erro físico≤0,08 m e manutenção de zero. A orientação final não foi prescrita. As falhas terminaram com os motivos corretos, sem declarar chegada.

## Combinação efetiva dos controladores

O caso livre permaneceu no PID. Nos dois casos com obstáculo houve exatamente `PID→AVOID→PID`. A primeira troca ocorreu em t=3,10 s, com frontal 0,64610 m e corredor para a meta bloqueado. À esquerda, o setor esquerdo tinha alcance livre de 3,5 m e o direito aproximadamente 0,525 m; a escolha foi +1. O espelho apresentou a abertura inversa e escolheu −1. O sentido permaneceu travado no episódio.

O retorno ocorreu em t=22,66 s à esquerda e t=23,02 s à direita, após as condições de frontal livre, corredor percebido livre e retenção temporal. Foram percorridos 1,16545 m e 1,18048 m enquanto o Fuzzy controlava o desvio; o PID retomou e concluiu a aproximação. O recálculo dos scans completos reproduziu os setores, os índices bloqueadores do corredor, todas as trocas, gates e resets.

As quatro regras de cada canal Fuzzy foram ativadas em ambos os desvios. As ativações e os comandos variaram com as medidas. Cada pertinência, antecedente AND, área, momento, saída e sinal físico foi recalculado; maior diferença: **1,17×10⁻¹⁵**. A quadratura usada aproxima o centroide: diferença máxima observada frente à integração analítica do mesmo agregado foi **6,69×10⁻⁶ m/s** no canal linear e **8,16×10⁻⁵ rad/s** no angular. Isso é diferença numérica de integração, não erro de percurso.

O PID teve P, I e D efetivamente não nulos nos dois canais. O recálculo independente do filtro, integral, anti-windup, saturação e gate apresentou diferença máxima de **1,12×10⁻¹⁴**. A velocidade máxima de roda observada foi 5,44301 rad/s, abaixo de 6,67 rad/s do modelo. Os twists aplicados correspondem a comandos publicados ou zero de segurança.

## Geometria, distância e contatos

Os hashes dos PROTOs coincidem com a [derivação do corpo preservada](fontes/GEOMETRIA_BURGER_REFERENCIA.json); seus limites foram recalculados. A inclinação máxima observada foi 0,88865°, levando a um limite radial conservador de 0,117463 m, contido no círculo adotado de 0,12 m. A menor folga amostrada foi 8,39 cm e 9,02 cm, superior ao critério prévio de 3 cm.

Foram classificados 27.960 pontos brutos de contato pelo volume dos obstáculos, incluindo altura, com tolerância geométrica de 1 mm. Nenhum foi associado aos obstáculos; os contatos com o piso permaneceram registrados. Não houve contatos elevados acima de 2,5 cm. As poses verdadeiras foram amostradas a cada 20 ms. Essas evidências demonstram separação nos ensaios observados, sem certificar colisão contínua entre amostras, outras geometrias ou hardware.

## Aquisição e relógios

As 1.116 aquisições nativas respeitaram fase de 100 ms e timestamps únicos. As 1.104 capturas ROS correspondem a aquisições reais; 1.089 foram aceitas para controle e 15 rejeitadas intencionalmente na perda de LiDAR. Os 12 scans não capturados pelo assinante estão **somente depois do último stamp ROS** de cada execução (1, 3, 1, 3, 2 e 2 respectivamente). Não há lacunas internas na captura de scans. O driver continua por alguns passos até seu encerramento; a auditoria não inventa scans finais nem afirma igualdade entre aquisição e captura ROS.

Os scans têm 360 feixes, centros angulares nativos, incremento negativo, frame `lidar_link` e snapshot com `time_increment=0`. Distâncias finitas inclusivas na faixa geram pontos; +Inf representa ausência de retorno até o alcance máximo para os setores, sem criar um ponto. A extrínseca base→LiDAR é (−0,03;0;0,173) m.

O corredor usa scan recente sem compensar o movimento até a odometria da decisão. A diferença entre esses stamps chegou a **0,10 s** nos percursos e a **0,32 s** no ensaio de perda do LiDAR antes do watchdog. Essa aproximação reativa foi preservada e explicitada. A odometria foi reintegrada dos encoders por formulação alternativa de ponto médio/sinc; truth permanece separada. A diferença XY máxima entre odom e truth foi 0,008553 m, sem correção pelo Supervisor.

## Parada nas interrupções

| Interrupção | Última mensagem aceita→primeiro zero, monotônico | Clock recebido no terminal | Zero aplicado após essa referência | Início de janela estável após essa referência | Percurso físico adicional |
|---|---:|---:|---:|---:|---:|
| LiDAR | 0,359297 s | 3,34 s | 0,02 s | 0,06 s | 0,003511 m |
| Odometria | 0,519970 s | 3,56 s | 0,02 s | 0,06 s | 0,003511 m |
| Timeout | Não aplicável | 2,06 s | 0,02 s | 0,06 s | 0,003511 m |

Os watchdogs dispararam pelo relógio monotônico conforme os limites prévios de 0,35 s e 0,5 s. O terminal foi seguido de publicação de zero, aplicação no driver e imobilidade, eventos distintos. A janela estável dura 0,5 s, com norma da velocidade XY<0,005 m/s e |ωz|<0,005 rad/s. Cortes temporais usam nanossegundos inteiros. Os intervalos referenciados ao último `/clock` recebido incluem transporte/agendamento e não medem apenas frenagem mecânica. Nas chegadas o robô já estava parado ao confirmar o terminal.

A injeção de perda de odometria registrou header=3,08 s e último clock recebido=3,06 s; não foram tratados como o mesmo instante. A publicação de ambos os sensores continuou e foi preservada após a rejeição local.

## Proveniência e limites

Os hashes dos snapshots, mundos, configurações, assets oficiais, 201 arquivos congelados de tentativa e derivados declarados coincidem. O [registro de proveniência](resultados/provenance_checks.json) e a [verificação de encerramento](resultados/process_cleanup.json) preservam os 18 grupos próprios ausentes. Os hashes de 44 fontes e seis saídas do [manifesto das figuras](plot_manifest.json) foram conferidos; a inspeção visual foi realizada pelo agente responsável pelos gráficos.

O [texto de achados](ACHADOS_DA_EXECUCAO.md) é coerente com o recálculo. O modo de emergência foi implementado, mas teve **zero acionamentos**: seu comportamento não foi validado dinamicamente nesta bateria. Também não se ensaiaram obstáculos móveis, becos sem saída, ruído, falhas simultâneas ou perda de sensor durante o desvio. Os casos de perda são rejeição no controlador, não emulação de todas as falhas possíveis de rede/hardware.

O parecer cobre o item 3 da página 19 de SRI5 em simulação, com parâmetros e metas próprios documentados. Não demonstra superioridade sobre outros controladores, caminho ótimo, estabilidade universal, SLAM ou execução da demonstração MATLAB da página 18.
