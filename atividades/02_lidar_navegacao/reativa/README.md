# Prática A03-2 — navegação com desvio de obstáculos por LiDAR

**Executada em 18/10/2026**, com o modelo oficial **TurtleBot3 Burger no Webots R2025a**, integrado ao ROS 2 Jazzy. O robô avançou, detectou obstáculos pelo LiDAR, escolheu a passagem lateral disponível, girou e retomou o avanço. Também foram verificados o comportamento sem leituras iniciais e a parada após perda de atualizações do sensor.

A [página 40 de SRI03](fontes/SRI03-pagina-040.txt) solicita navegação com velocidade fixa definida e desvio por LiDAR. A [página 11](fontes/SRI03-pagina-011.txt) permite outros simuladores. Foi usado o Webots disponível na máquina, com arquivos oficiais do Burger obtidos da versão R2025a; não foi instalado o pacote TurtleBot3 para Gazebo. A prática anterior de conversão cartesiana permanece registrada separadamente no Gazebo.

## Resultado observado

![Trajetórias nos três cenários de navegação](resultados/trajetorias_desvio_lidar.png)

| Ensaio final | Resultado | Medida observada |
|---|---|---|
| Espaço livre | Avançou e parou ao término | 1,104 m percorridos; nenhum giro comandado. |
| Obstáculo frontal, saída à esquerda | Girou à esquerda, retomou o avanço e ultrapassou a caixa | 3,396 m percorridos; folga conservadora mínima amostrada de 0,185 m. |
| Obstáculo frontal, saída à direita | Girou à direita, retomou o avanço e ultrapassou a caixa | 3,399 m percorridos; folga conservadora mínima amostrada de 0,199 m. |
| Perda de atualizações após movimento | Watchdog comandou parada e o robô permaneceu imóvel depois de estabilizar | 0,515 m percorridos antes da injeção; comando de parada 0,387 s de parede após a injeção. |
| Nenhuma leitura aceita desde o início | Movimento não foi liberado | Todos os comandos lineares e angulares foram zero; deslocamento de acomodação física de aproximadamente 0,0000025 m. |

Os cinco cenários finais passaram nas **52 verificações da avaliação de execução**, detalhadas em [summary.json](resultados/summary.json). Esse número conta verificações internas dos ensaios, não observações estatisticamente independentes. Os [dados tabulados](resultados/metricas_cenarios.csv) e a [seleção explícita de execuções](resultados/selected_runs.json) permitem localizar cada evidência.

Nos dois cenários com obstáculos, o centro do robô ultrapassou X = 1,62 m, correspondente à face posterior da caixa mais o raio conservador da base. As posições finais foram aproximadamente `(2,060; 2,411) m` e `(2,029; −2,439) m`. O controle não recebeu esses pontos como metas; eles são resultados medidos, usados somente para avaliar a passagem pelo obstáculo.

## Como o controle funciona

O driver oficial publica mensagens `sensor_msgs/msg/LaserScan` com **360 feixes**, alcance declarado de aproximadamente **0,12 a 3,5 m** e frame `LDS-01`. Nesta versão, o incremento angular é negativo. Cada setor é formado pelo ângulo calculado a partir dos metadados da mensagem, sem presumir posições fixas no vetor.

O controlador [reactive_controller.py](scripts/reactive_controller.py) utiliza o menor retorno confiável em três setores: frente ±25°, esquerda 30° a 110° e direita −110° a −30°. Retornos infinitos positivos são tratados como ausência de superfície até o alcance máximo neste simulador; NaN, infinito negativo e valores finitos fora do intervalo são descartados. Setor obrigatório sem leituras confiáveis leva à parada.

| Parâmetro adotado | Valor |
|---|---:|
| Comando linear durante avanço | 0,15 m/s |
| Comando angular durante giro | ±0,65 rad/s |
| Início do giro, distância frontal | ≤ 0,60 m |
| Liberação para voltar a avançar | ≥ 0,85 m |
| Limite de idade desde a última recepção aceita | 0,50 s de parede |
| Período do controle | 0,05 s de parede |
| Raio conservador para avaliação da base | 0,12 m |

Ao encontrar obstáculo frontal, o robô escolhe o lado com maior distância disponível e mantém o sentido do giro até liberar a frente. Os limiares distintos de entrada e saída evitam alternância rápida. A interpretação adotada de velocidade fixa é **um único comando linear durante o avanço**; giros no lugar, espera, proteção e término usam velocidade linear zero. Esses parâmetros são escolhas da implementação, não critérios numéricos atribuídos ao professor.

A pose do Supervisor é usada para registrar trajetória e limitar a duração do ensaio. Ela não escolhe o sentido do desvio nem fornece uma rota ao controlador. O [plugin das rodas](scripts/wheel_driver.py) converte os comandos em velocidades dos motores e possui seu próprio limite de idade do comando. Não foi realizado ensaio específico de encerramento abrupto do controlador, portanto não se atribui esse resultado ao teste de perda de LiDAR.

## Velocidade e parada

![Comandos lineares e velocidades observadas](resultados/velocidade_e_paradas.png)

O comando nominal constante não implica velocidade física instantaneamente constante: aceleração, acomodação e parada aparecem na medição. Os gráficos foram gerados diretamente da telemetria selecionada, com o mesmo intervalo vertical para comparação entre os ensaios. [Trajetórias em SVG](resultados/trajetorias_desvio_lidar.svg) e [velocidades em SVG](resultados/velocidade_e_paradas.svg) também estão disponíveis.

No teste de perda de LiDAR, o driver continuou publicando e os scans foram preservados, mas o controlador deixou deliberadamente de aceitar atualizações após aproximadamente 4 s de simulação. Essa é uma injeção de falha na entrada de controle, não uma falha física do sensor. O comando de parada apareceu 0,387 s de parede após a primeira mensagem rejeitada; o limiar de 0,50 s é contado desde a **última mensagem aceita**, que ocorreu antes dessa rejeição. A trajetória confirmou imobilidade após a estabilização. Não se deve interpretar 0,387 s como tempo até imobilidade física.

## Geometria, contatos e limites

A folga tabelada é a distância entre o centro da base e a superfície dos obstáculos, menos uma envoltória circular de raio 0,12 m. Ela considera o tamanho do robô; não é o valor bruto do LiDAR. A derivação a partir das colisões do modelo está em [GEOMETRIA_BURGER.json](GEOMETRIA_BURGER.json). O sensor está deslocado aproximadamente `(−0,03; 0; 0,173) m` em relação à origem da base.

O Supervisor registrou poses, velocidades e contatos físicos. O indicador de contato com obstáculo classifica contatos acima de Z = 0,025 m, separando-os dos contatos esperados com o chão. É uma heurística; os pontos de contato completos foram preservados, e a separação geométrica é uma conferência complementar. Não foram observados contatos elevados nos cenários finais e as folgas amostradas dos dois desvios foram positivas. A [auditoria independente](AUDITORIA_INDEPENDENTE.md) verifica as evidências e explicita o alcance dessas conclusões.

Os cenários usam objetos estáticos, piso plano e ruído do sensor configurado como zero. O controlador é reativo: não tem destino, mapa ou mecanismo de recuperação da direção original. Os resultados não demonstram solução de becos sem saída, obstáculos dinâmicos, SLAM ou robustez em robô físico. O watchdog atual detecta falta de novas recepções aceitas, mas não identifica replay de mensagens com timestamp congelado. A execução solicitou renderização por software; não há comprovação de aceleração pela RTX nesta prática.

## Registro da correção durante os ensaios

A primeira implementação da injeção de perda de scan misturou o timestamp ROS em época de sistema com segundos de simulação do Webots. A tentativa `attempts/20261018T180459Z/scan_loss` acionou a falha antes de haver movimento e foi rejeitada como evidência de perda após movimento. Ela permanece no pacote, junto ao teste inicial correspondente.

A condição de injeção foi corrigida para usar o tempo de simulação observado. Os testes de perda e ausência inicial foram repetidos em `attempts/20261018T180722Z`, com snapshots do código corrigido. Os cenários de navegação, que não ativavam a injeção, mantêm suas execuções originais. `selected_runs.json` e `summary.json` identificam as tentativas finais e as substituídas.

Os cabeçalhos LaserScan mantêm seus timestamps originais ROS de sistema. `t_sim` na trajetória é tempo Webots; latência e watchdog usam relógio monotônico de parede. Essas bases não foram subtraídas entre si nos resultados finais.

## Evidências e reprodução

- [README da execução](README_EXECUCAO.md): ambiente, versões, comandos, dependências e encerramento de processos.
- [Método e critérios](METODO_E_CRITERIOS.md): enunciado, fontes oficiais e limites de avaliação.
- [Auditoria independente](AUDITORIA_INDEPENDENTE.md): recálculo a partir dos registros, separado do avaliador da execução.
- [Manifesto dos modelos](assets/manifest.json): URLs oficiais, hashes de origem e hashes após adaptação apenas dos caminhos de recursos locais.
- `attempts/`: mundos, configurações, logs, snapshots de scripts, scans completos, comandos e observações físicas de todas as tentativas.
- [Código dos gráficos](plot_navigation.py) e [manifesto dos gráficos](plot_manifest.json): entradas exatas utilizadas nas figuras.

Os scripts mantêm novas execuções em pastas datadas. As instruções do README da execução devem ser seguidas no Ubuntu/WSL, onde Webots e ROS 2 já estão disponíveis. Nenhum resultado é atribuído a hardware físico.

## Continuidade da disciplina

Esta prática completa tecnicamente A03-2. O inventário passa a **4 práticas executadas e 7 pendentes**: frames TF da base/LiDAR/rodas, acumulação de LiDAR em odom, PID, Fuzzy, combinação PID/Fuzzy, detecção de objetos e rota com Nav2. O próximo passo é montar e conferir a árvore TF pedida na aula seguinte.

O material está preparado para o compilado técnico; não houve envio ao professor/AVA nem comprovação de entrega ou aprovação acadêmica.
