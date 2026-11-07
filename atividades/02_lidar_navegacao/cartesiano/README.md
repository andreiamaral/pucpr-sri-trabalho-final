# Prática LiDAR — coordenadas cartesianas e gráfico 2D

**Executada em 18/10/2026**, no Gazebo Harmonic 8.15.0 com ROS 2 Jazzy, Ubuntu 24.04 via WSL. A atividade A03-1, definida localmente a partir da [página 40 de SRI03](fontes/SRI03-pagina-040.txt), foi implementada: coletar LiDAR, converter distâncias e ângulos para coordenadas cartesianas e apresentar os pontos em um gráfico 2D.

## Resultado

![Retornos LiDAR convertidos para coordenadas cartesianas](resultados/lidar_cartesiano_2d.png)

| Medida | Resultado |
|---|---:|
| Varreduras completas recebidas | 20 |
| Feixes por varredura | 720 |
| Leituras no conjunto | 14.400 |
| Leituras válidas convertidas no conjunto | 12.680 |
| Infinitos positivos excluídos | 1.720 |
| Pontos na varredura representada | 634 |
| Infinitos positivos na varredura representada | 86 |
| Distâncias finitas observadas | 1,558694 a 5,050962 m |
| Alcance configurado | 0,1 a 12 m |
| Carimbos de tempo simulados | 1,0 a 2,9 s, passo de 0,1 s |

O gráfico representa **a primeira mensagem recebida com ao menos uma leitura válida**, índice 0, carimbo de tempo 1,000 s. Essa regra foi aplicada antes da análise visual. As 20 varreduras são idênticas porque o sensor e os obstáculos estão estáticos e não há ruído configurado; não representam 20 cenas independentes. Os totais contam leituras, não obstáculos ou pontos físicos únicos.

## Como foi feita a conversão

Para cada índice original `i` da mensagem `sensor_msgs/msg/LaserScan`:

```text
theta_i = angle_min + i * angle_increment
x_i = ranges[i] * cos(theta_i)
y_i = ranges[i] * sin(theta_i)
```

Os ângulos estão em radianos e as coordenadas em metros. Só entram no gráfico distâncias finitas dentro dos limites inclusivos `range_min <= ranges[i] <= range_max`. O índice original é preservado após a filtragem. Nesta captura, os 86 descartes por mensagem são infinitos positivos; não houve NaN, infinito negativo ou distância finita fora do intervalo.

O conversor mantém todos os feixes, inclusive os rejeitados e seus motivos, em [all_beams.csv](resultados/all_beams.csv). Também exporta os [720 feixes da mensagem selecionada](resultados/selected_scan_all_beams.csv) e os [634 pontos válidos](resultados/selected_scan_points.csv). Os parâmetros recebidos, contagens e verificações estão em [summary.json](resultados/summary.json).

## O que o gráfico mostra

O sensor está no ponto `(0, 0, 0,3)` do mundo simulado, sem rotação. O frame recebido é `lidar_estatico/sensor_link/gpu_lidar`; o gráfico usa esse referencial local, com X à frente, Y à esquerda e escala igual nos eixos. Nesta pose específica, XY local coincide com XY do mundo, mas não foi aplicada nenhuma transformação TF.

O cenário contém três paredes e duas caixas. Os pontos delineiam as superfícies visíveis: parede traseira em torno de X = −4 m, paredes laterais em Y = ±3 m e faces das caixas frontal e diagonal. As caixas ocultam trechos das paredes. A abertura frontal permite raios sem interseção até o alcance máximo, que chegam como infinito.

Uma única varredura não revela as faces ocultas dos objetos. A visualização é uma nuvem local de retornos; não foi construída grade de ocupação, mapa acumulado ou SLAM. Também não foi executado movimento ou desvio de obstáculos nesta atividade.

## Conferência dos resultados

- **7 testes sintéticos passaram** durante a implementação: direções cardeais, filtros com preservação de índices, limites inclusivos, uso do incremento recebido, preservação da entrada, metadados inválidos e codificações/frame inválidos. Código: [test_conversion.py](test_conversion.py).
- **11 verificações da captura passaram**, com hashes, estrutura completa e encerramento dos processos criados: [capture_verification.json](capture/capture_verification.json) e [cleanup_verification.json](capture/cleanup_verification.json).
- A conversão inversa produziu erro máximo de distância de `8,88 × 10⁻¹⁶ m` e de ângulo de `2,45 × 10⁻¹⁶ rad`. Isso verifica a aritmética da conversão, não a precisão do sensor.
- Uma [auditoria independente](AUDITORIA_INDEPENDENTE.json), sem importar o conversor, recalculou as 12.680 coordenadas válidas e conferiu todos os 14.400 índices do CSV: nenhuma diferença numérica observada, nenhum índice ausente ou duplicado.
- O último ângulo calculado difere de `angle_max` em aproximadamente `3,70 × 10⁻⁷ rad`, dentro da tolerância numérica declarada no conversor.
- Um cálculo analítico de interseção raio–caixa, usando as cinco geometrias do SDF, concordou com a classificação válido/sem retorno de todos os raios. Na primeira varredura, o resíduo absoluto de distância foi mediana **1,62 mm**, P95 **7,33 mm**, máximo **16,44 mm**. São diferenças descritivas deste cenário simulado, sem limiar oficial de aceitação ou inferência de precisão de hardware.
- O PNG foi inspecionado visualmente: pontos separados, origem identificada, eixos em metros e proporção 1:1. A [versão SVG](resultados/lidar_cartesiano_2d.svg) permite ampliar sem perda de resolução.

`time_increment` e `scan_time` vieram como zero pelo bridge e foram preservados. O intervalo entre mensagens foi medido pelos carimbos de tempo; não se inferiu a duração de aquisição de cada raio. Foi solicitada renderização por software (`LIBGL_ALWAYS_SOFTWARE=1`): o nome `gpu_lidar` do sensor não demonstra uso da RTX nesta execução.

## Evidências e reprodução

Os [dados brutos completos](dados/laserscan_gazebo_20scans.json) têm SHA-256 `7bff3a5f164ece1a65b71a9cae2f7da4a3b6c4f17cf38984b9a43ea9fcef3de2`. O JSON preserva os infinitos como strings para manter o formato estrito. Os antigos logs de terminal estavam truncados e não foram usados como entrada.

[README da coleta](capture/README_COLETA.md) registra mundo, parâmetros, comandos, versões, logs e encerramento dos processos. [Método e critérios](METODO_E_CRITERIOS.md) reúne os extratos dos slides e as referências oficiais. O cenário executado está em [lidar_pratica.sdf](capture/lidar_pratica.sdf); o SDF histórico em `fontes/` é apenas material de consulta.

Para recalcular em uma **pasta de saída nova**, a partir desta pasta, use Python 3. A conversão e a auditoria usam a biblioteca padrão; o gráfico requer matplotlib, já disponível no Ubuntu/WSL desta máquina.

```bash
python3 convert_scan.py dados/laserscan_gazebo_20scans.json --output resultados_reproducao
python3 plot_lidar.py resultados_reproducao
```

O conversor recusa uma pasta de resultados não vazia. Para repetir a coleta, siga as instruções do README de coleta e use uma nova pasta: o runner tem nomes de saída fixos. Os caminhos absolutos registrados nos JSON são a proveniência da execução original; as evidências e os links deste pacote podem ser consultados após mover ou extrair a pasta.

## Registro no percurso da disciplina

Com esta execução, o inventário passa a **3 práticas com evidência técnica e 8 ainda pendentes**: dois exercícios de turtlesim da Aula 2 e a conversão LiDAR da Aula 3 executados. A próxima prática é A03-2, navegação com desvio de obstáculos. Seguem pendentes também frames TF, acumulação em odom, PID, Fuzzy, combinação PID/Fuzzy, detecção de objetos e rota com Nav2.

O resultado está preparado para compor o compilado técnico da disciplina. A execução não comprova envio ao professor/AVA, entrega ou aprovação acadêmica.
