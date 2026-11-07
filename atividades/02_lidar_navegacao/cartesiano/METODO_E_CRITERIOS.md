# LiDAR cartesiano — método e critérios

Data: 18/10/2026. Registro metodológico da atividade 1 da Aula 3. Os resultados numéricos da execução ficam no relatório e no `summary.json`; este documento não substitui a evidência da captura.

## O que a aula solicita

A [página 40 do SRI03](fontes/SRI03-pagina-040.txt) solicita coletar dados de LiDAR, converter para coordenadas cartesianas e apresentar um gráfico com aparência de mapa 2D. As [páginas 35](fontes/SRI03-pagina-035.txt), [36](fontes/SRI03-pagina-036.txt) e [37](fontes/SRI03-pagina-037.txt) descrevem `LaserScan`, a correspondência entre índices e ângulos e o tópico `/scan`. A navegação com desvio de obstáculos é a atividade 2, distinta desta conversão.

## Conversão e filtragem

Para cada índice original `i` da lista `ranges`:

```text
theta_i = angle_min + i × angle_increment
x_i = r_i × cos(theta_i)
y_i = r_i × sin(theta_i)
```

Usar radianos nas funções trigonométricas e metros nas coordenadas. Manter o índice original mesmo após descartar leituras; não renumerar os pontos válidos nem substituir os ângulos por uma interpolação entre os extremos. A interpretação dos campos segue a [definição oficial de LaserScan no ROS 2 Jazzy](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/LaserScan.msg).

Aceitar somente valores finitos com `range_min <= r_i <= range_max`. Os limites são inclusivos. Contabilizar separadamente NaN, infinito positivo, infinito negativo, valores abaixo do mínimo e acima do máximo. Retorno inválido não vira ponto na origem ou obstáculo no alcance máximo. Rejeitar codificações inesperadas, incluindo reticências de uma exportação incompleta.

Conferir a consistência de `angle_min + (N-1) × angle_increment` com `angle_max`, admitindo a tolerância numérica declarada na implementação. Uma divergência deve aparecer no relatório; não deve ser corrigida silenciosamente alterando os dados. Guardar a captura original, seu hash e os metadados utilizados.

## Referencial, tempo e interpretação

O gráfico representa os retornos no `header.frame_id` recebido, com origem no sensor. Ângulo zero segue +x; os ângulos crescem em torno de +z. Na convenção corporal ROS, +x aponta à frente, +y à esquerda e +z para cima. A escala dos eixos do gráfico deve ser igual. Referência de unidades e orientação: [REP-103 oficial](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0103.rst).

Preservar `header.stamp`: ele corresponde ao primeiro raio segundo a mensagem ROS. Registrar `time_increment` e `scan_time`; se vierem zerados, não inferir duração de aquisição a partir desses campos. Com sensor em movimento, projetar sem compensação temporal pode distorcer superfícies. A execução desta atividade usa um sensor estático em simulação.

Uma varredura mostra superfícies visíveis a partir de uma posição. Não comprova espaço livre atrás dos retornos, ambientes ocultos, localização global ou mapa de ocupação. Não há fusão entre varreduras, transformação para `odom`/`map` ou SLAM nesta prática. Coletar várias mensagens permite registrar repetibilidade e totais; o gráfico principal seleciona uma mensagem por regra explícita.

## Fonte Gazebo e registros antigos

O [SDF histórico do tutorial de sensores](fontes/sensor_tutorial_historico.sdf), copiado para consulta e não executado nesta prática, configura 640 amostras horizontais, aproximadamente ±80°, alcance 0,08–10 m e atualização de 10 Hz. O sensor tem um deslocamento em relação ao chassis. Esses parâmetros descrevem aquele cenário histórico, não os valores da nova execução. Usar sempre os metadados efetivamente recebidos; não aplicar a pose do chassis como se fosse a origem do sensor. A [documentação oficial Gazebo Harmonic](https://gazebosim.org/docs/harmonic/sensors/) explica essas configurações e a diferença entre mensagem Gazebo e ROS.

Verificação independente em 18/10/2026: tanto `evidencias/lidar.log` quanto `evidencias_jazzy/mvsim_lidar.log` contêm apenas 128 valores de distância seguidos pelo elemento literal `'...'`. São saídas truncadas de terminal, insuficientes para reconstruir uma varredura completa. Não foram aceitas como entrada desta prática. Uma coleta nova completa deve ser identificada como medição simulada, sem atribuí-la a hardware físico.

## Critérios de validação

- Testes matemáticos independentes: direções cardeais, limites inclusivos, descarte de valores inválidos e preservação dos índices.
- Consistência inversa: `hypot(x,y)` reproduz a distância; `atan2(y,x)` reproduz o ângulo módulo `2π` para distâncias positivas.
- Contabilidade: total de raios = válidos + descartados, sem completar valores ausentes.
- Auditoria de captura: número de mensagens, número de raios por mensagem, frame, timestamps, hash da entrada e coerência angular registrados.
- Inspeção do gráfico: eixos em metros, proporção 1:1, origem identificada e somente retornos válidos; sem linhas que inventem continuidade entre obstáculos.

Os testes sintéticos verificam o código. Somente os dados novos capturados no simulador compõem os resultados da execução.

## Auditoria independente da execução

A [auditoria reproduzível](audit_independent.py) não importa o conversor. Ela relê a captura, calcula os pontos novamente e compara os resultados com o CSV; também lê a geometria das cinco caixas diretamente do SDF e calcula a primeira interseção de cada raio com suas faces. Os detalhes estão em [AUDITORIA_INDEPENDENTE.json](AUDITORIA_INDEPENDENTE.json).

- 20 mensagens completas de 720 raios: 14.400 leituras, sendo 12.680 válidas e 1.720 infinitas positivas, excluídas do gráfico.
- Cada varredura contém 634 retornos válidos e 86 sem retorno finito. As distâncias se repetem exatamente entre as 20 mensagens no cenário estático sem ruído configurado; não são 20 posições ou ambientes diferentes.
- Timestamps estritamente crescentes, com intervalos de aproximadamente 0,1 segundo. Isso mede o intervalo entre mensagens no tempo do sensor, não a duração de aquisição de cada raio.
- Hashes da captura e do SDF coincidem com os registrados na coleta. As 12.680 coordenadas válidas do CSV coincidem com o recálculo independente, sem diferença numérica observada.
- As classes “atinge geometria” e “sem interseção no alcance” coincidem com a classificação válida/infinita em todos os raios.
- Comparando os 634 retornos da primeira varredura com as interseções geométricas ideais: resíduo absoluto mediano de 0,001623 m, percentil 95 de 0,007330 m e máximo de 0,016441 m. O percentil usa interpolação linear. São diferenças descritivas deste simulador/cenário, sem limiar oficial aplicado e sem garantia de precisão de hardware.

O confronto geométrico considera o sensor a 0,3 m de altura e orientação nula, com obstáculos alinhados aos eixos. Não adiciona os pontos ideais ao gráfico nem modifica as medições capturadas.
