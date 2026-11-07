# A03-2 — auditoria independente da execução

**Parecer: cinco cenários finais aprovados tecnicamente dentro do escopo ensaiado.** Foram satisfeitas 81 verificações aplicadas aos cenários selecionados em [selected_runs.json](resultados/selected_runs.json). O recálculo usa somente a biblioteca padrão de Python e não importa o controlador, o driver ou o verificador do executor. Código: [audit_navigation.py](audit_navigation.py). Evidências completas: [AUDITORIA_INDEPENDENTE.json](AUDITORIA_INDEPENDENTE.json).

## Resultados conferidos

| Cenário | Percurso observado | Folga mínima do círculo de 0,12 m | Resultado |
|---|---:|---:|---|
| Ambiente livre | 1,103936 m | Sem obstáculos no cenário | Avançou sem giro reativo |
| Obstáculo frontal, saída à esquerda | 3,396161 m | 0,185221 m | Virou à esquerda, retomou avanço e ultrapassou o obstáculo |
| Obstáculo frontal, saída à direita | 3,399156 m | 0,199349 m | Virou à direita, retomou avanço e ultrapassou o obstáculo |
| Perda de entrada LiDAR após movimento | 0,575936 m | Sem obstáculos no cenário | Parada por watchdog confirmada |
| Sem entrada LiDAR inicial | 0,000002494 m | Sem obstáculos no cenário | Nenhum comando de movimento; variação micrométrica de assentamento |

Nos dois cenários com obstáculos, a coordenada máxima X foi respectivamente 2,060405 m e 2,029111 m. Ambos ultrapassaram o plano X=1,62 m, que corresponde à face posterior do bloco frontal somada ao raio de 0,12 m. Houve retomada de avanço depois do giro.

A mediana da velocidade longitudinal observada durante comando de avanço foi aproximadamente **0,150000 m/s**. O comando linear de avanço é fixo em 0,15 m/s; em giros e paradas é zero. As medianas angulares observadas nos giros foram aproximadamente +0,584863 e −0,584858 rad/s, frente aos setpoints de ±0,65 rad/s. Essa diferença confirma a necessidade de distinguir comando e resposta dinâmica.

## Independência e rastreabilidade

Foram relidos os registros brutos de scans, comandos, trajetória, eventos, configurações e mundos. O relatório guarda hashes dessas fontes e dos snapshots do controlador/driver utilizados em cada tentativa. Os resultados do executor coincidem com o recálculo independente de percurso, deslocamento, inclinação e folga; seus hashes declarados continuam válidos.

Todos os setores de LiDAR registrados nos comandos foram recalculados a partir do scan aceito mais recente, usando o tempo monotônico de recepção. O incremento angular recebido é negativo; a derivação por ângulo preserva a orientação correta. No início dos cenários com obstáculos, os mínimos dos setores também foram confrontados com interseções analíticas de raios e caixas, incluindo a parede lateral que alcança parte do setor frontal. A direção escolhida corresponde ao lado com maior distância livre no scan.

A revisão dos snapshots confirma que pose e geometria do ambiente não escolhem a direção do controle. A posição é usada na avaliação, enquanto o tempo da observação limita o ensaio. Comandos de avanço, giro e parada seguem os estados declarados; os comandos das rodas correspondem ao raio de 0,033 m e à separação de 0,16 m do modelo.

## Footprint, inclinação e contatos

O cálculo geométrico usa o centro da base e os obstáculos do mundo efetivamente executado; as dimensões e posições das caixas foram reconferidas no arquivo `.wbt`. Não se confundiu distância ao LiDAR com folga da carroceria. A derivação do envelope está em [GEOMETRIA_BURGER.json](GEOMETRIA_BURGER.json).

A maior inclinação observada foi 0,888651°. Como verificação conservadora adicional, o limite radial vertical de 0,114206 m foi acrescido de `0,21 × sin(inclinação)`, usando 0,21 m como limite superior de altura dos volumes de colisão do modelo. O maior limite ajustado foi 0,117463 m, ainda dentro do círculo de 0,12 m. Essa verificação cobre as inclinações observadas; não valida tombamento ou peças adicionadas ao robô.

A leitura de contatos incluiu os descendentes do robô. Foram observados contatos de apoio ao chão em todos os ensaios, demonstrando atividade do monitor. Nenhum ponto de contato registrado caiu nos volumes dos obstáculos, usando tolerância geométrica de 1 mm. Isso complementa a heurística do executor que conta contatos com Z acima de 0,025 m; ela, isoladamente, não seria uma prova geral de ausência de colisões. As folgas positivas também foram verificadas nas poses amostradas, com passo de aproximadamente 20 ms.

## Paradas e correção dos relógios

O ensaio final de perda de scan recusou novas mensagens para o controle depois de o robô já estar em movimento, preservando as mensagens na gravação e a observação da trajetória. A primeira parada por dado vencido ocorreu com **0,514797 s desde a última recepção aceita**. O maior módulo da velocidade XY observado após 0,3 s simulados adicionais foi aproximadamente 0,00005082 m/s; os comandos aplicados permaneceram zerados.

No último meio segundo simulado de todos os cenários finais, as velocidades linear XY e angular em yaw, o deslocamento e os comandos confirmaram a parada. Os limites diagnósticos desta auditoria foram 0,005 m/s, 0,005 rad/s e 0,001 m de variação de posição; são escolhas de conferência numérica, não exigências do professor ou especificações de segurança.

Foi preservada uma tentativa anterior defeituosa em `attempts/20261018T180459Z/scan_loss`: misturava o carimbo ROS de época/parede do LaserScan com segundos de simulação Webots e, por isso, recusava scans desde o início. Ela **não demonstra perda após movimento** e reprova esse critério na auditoria. O executor corrigiu a injeção para usar a evolução do tempo do simulador e repetiu os ensaios afetados em `attempts/20261018T180722Z`. O watchdog mede tempo monotônico de recepção; os carimbos originais foram mantidos como evidência.

## Limites do parecer

Os resultados são de cenários simulados, estáticos e sem ruído configurado, com cinco condições controladas. Não demonstram segurança universal, cobertura de todo ambiente, ausência contínua de colisões entre amostras, detecção de obstáculos fora do plano, reação a todos os padrões de dados inválidos, recuperação de becos sem saída ou robustez de hardware.

O teste de perda é uma recusa controlada de atualizações de entrada, não o desligamento físico do sensor. Os watchdogs detectam ausência de mensagens/comandos recebidos; scans antigos retransmitidos continuamente ou travamento integral dos processos não foram comprovados por estes ensaios. Nenhuma simulação foi reexecutada pelo revisor, e os dados capturados permaneceram intactos. Aprovação técnica deste escopo não equivale a entrega ou aprovação acadêmica.
