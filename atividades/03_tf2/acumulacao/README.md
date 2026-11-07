# Mapa acumulado de LiDAR em odom — 18/10/2026

**A04-2 executada tecnicamente no Webots R2025a e ROS 2 Jazzy**, conforme SRI4-TF p. 35. Durante um percurso real simulado de 4,650 m, o coletor transformou 363 varreduras pelo TF do instante de aquisição e acumulou 108.842 pontos no referencial odom.

![Mapa acumulado em odom](resultados/mapa_acumulado_odom.png)

## Resultado medido

| Medida | Resultado observado |
|---|---:|
| Aquisições LiDAR únicas e transformadas | 363 |
| Raios por varredura | 360 |
| Raios no total | 130.680 |
| Pontos válidos acumulados | 108.842 |
| Retornos infinitos positivos descartados | 21.838 |
| Duplicatas / falhas de transformação | 0 / 0 |
| Percurso real observado | 4,650 m |
| Percurso estimado por encoders | 4,647 m |
| Deslocamento líquido observado | 4,222 m |
| Diferença final de posição: encoders × referência | 2,46 cm |
| Diferença final de yaw, em módulo | 0,893° |
| Células de 10 cm com pelo menos um retorno | 384 |

As varreduras aceitas vão de 0,1 a 36,3 s do relógio simulado, com intervalo de 0,1 s. O controle navegou por cerca de 35 s, realizou três giros reativos e retomadas de avanço; a parada física final foi observada. O coletor e o controlador têm janelas diferentes: 363 scans no acumulador e 360 no controlador. Isso está detalhado no registro de execução.

As células contam **retornos de superfície**, não área livre explorada nem ocupação probabilística. Múltiplas observações da mesma parede em instantes distintos permanecem no conjunto. Não são amostras independentes para uma inferência estatística sobre desempenho.

## Como a prática foi executada

O modelo usado é o **TurtleBot3 Burger oficial do Webots R2025a**, com duas rodas motrizes, LiDAR LDS-01 e ambiente local de quatro paredes e duas caixas/barreiras. O robô se moveu pela dinâmica do simulador, usando comandos reativos ao LiDAR. Não houve imposição de poses durante o percurso. Essa geometria difere do modelo didático de quatro rodas da A04-1.

A árvore usada na acumulação é:

```mermaid
graph LR
    O[odom] -->|encoders; dinâmica| B[base_link]
    B -->|montagem fixa| L[lidar_link]
```

O primeiro par válido dos sensores de posição das rodas, em t=0,02 s, define a origem planar de odom. Os incrementos medidos são integrados por arco diferencial, com raio de roda de 0,033 m e separação efetiva de `0,16 × 1,112 = 0,17792 m`. O fator 1,112 vem do YAML oficial instalado, preservado com origem e hash; não foi ajustado aos resultados deste ensaio. A separação física nominal de 0,16 m continua usada na atuação.

A montagem real do sensor é `base_link → lidar_link = (−0,03; 0; 0,173) m`, quaternion identidade. A altura de 0,20 m do exercício anterior não foi reutilizada. A pose real do Supervisor não corrige odom; serve somente ao alinhamento inicial e à avaliação. O alinhamento da referência usa XY/yaw iniciais, e a projeção de referência usa a orientação 3D medida do corpo. O mapa produzido pela odometria permanece planar.

O adaptador lê `getRangeImage()` do sensor nativo, uma vez por aquisição de 100 ms, em passos básicos de 20 ms. As distâncias não são geradas por interseções com a geometria conhecida. Metadados efetivos: 360 raios, uma camada, FOV 6,28318 rad e alcance 0,12–3,5 m. Usa os centros de pixel do motor Webots: `angle_increment=−FOV/N`, `angle_min=FOV/2+angle_increment/2`. Essa decisão está fundamentada no código oficial; a conversão usa os metadados publicados, preservando os índices originais.

Para cada raio finito dentro do alcance:

```text
alpha_i = angle_min + i × angle_increment
p_lidar = [r_i cos(alpha_i), r_i sin(alpha_i), 0, 1]
p_odom(t) = T_odom_base(t) × T_base_lidar × p_lidar
```

O publicador registra `/clock`, Odometry e TF usando o tempo Webots. O coletor consulta `lookup_transform('odom', scan.header.frame_id, scan.header.stamp)` no instante exato do scan; enfileira enquanto aguarda a TF e a referência de avaliação. Não substitui a consulta pela transformação mais recente. A imagem fixed foi tratada como snapshot integral, com `time_increment=0`; não houve compensação por feixe de uma varredura física sequencial.

Fonte do enunciado: [SRI4-TF p. 35](fontes/SRI4-TF-pagina-035.png). [Método e fontes oficiais](METODO_E_CRITERIOS.md) e [guia técnico da execução](README_EXECUCAO.md) detalham as decisões e os parâmetros do controle.

## Comparação dos referenciais

![Comparação: sensor fixo, odom e referência real](resultados/comparacao_referenciais.png)

Os três painéis usam os mesmos retornos válidos, a mesma escala e cores de tempo. A geometria cinza é referência conhecida para avaliação; não foi adicionada à nuvem de pontos. A figura principal e a comparação mostram todos os pontos válidos, sem redução espacial.

| Projeção dos mesmos retornos | Mediana (m) | P95 (m) | Máximo (m) |
|---|---:|---:|---:|
| Sensor fixado na pose inicial; movimento ignorado | 0,427746 | 1,317463 | 1,918231 |
| Transformação para odom por encoders | 0,006927 | 0,027959 | 0,550895 |
| Referência pela pose verdadeira do simulador | 0,000314 | 0,024887 | 0,550939 |

O resíduo é a distância do ponto ao **contorno XY conhecido mais próximo** das paredes/caixas. Não é erro de localização, erro do primeiro obstáculo interceptado pelo raio ou prova de precisão em hardware. P95 usa interpolação linear. A contraprova da figura mantém a montagem do LiDAR `(−0,03; 0; 0,173)` m e fixa a base na origem; difere da sobreposição de coordenadas puras do sensor também registrada pelo executor.

## Auditoria e retornos extremos

A [auditoria independente](AUDITORIA_INDEPENDENTE.md) aprovou **46 verificações**. Recalculou a odometria a partir dos encoders nativos, conferiu scans contra as aquisições nativas, TF no timestamp, composição, filtragem, pontos, trajetória, parada e superfícies. O maior erro de recálculo das coordenadas foi `1.831e-15 m`, contra tolerância diagnóstica de `1e−9 m`. Isso mede consistência aritmética, não exatidão física. O executor também aprovou suas 16 verificações.

Os valores extremos foram preservados. Na referência pela pose real, 20 dos 108.842 pontos têm resíduo de superfície acima de 5 cm e seis acima de 10 cm. O maior, aproximadamente 0,55094 m, ocorre no scan `scan_00035`, t=3,6 s, raio 315: o retorno de cerca de 1,3541 m está entre vizinhos de 0,5608 e 2,1453 m, junto a uma borda de profundidade. Coordenadas, TF e altura foram conferidas. O comportamento é compatível com artefato nessa descontinuidade; a causa não foi provada. Nenhum desses retornos finitos foi removido para melhorar o gráfico.

A auditoria também calculou a primeira interseção analítica de cada raio com caixas. Seu maior erro de alcance é cerca de 3,341 m em um raio que tangencia uma caixa por aproximadamente 0,54 mm; o erro de superfície desse mesmo ponto é apenas cerca de 0,000536 m. São métricas distintas e sensíveis de formas diferentes às bordas. Os diagnósticos e os maiores casos estão nos arquivos de auditoria.

## Alcance e limites

O ambiente é estático e o ruído do LiDAR foi configurado como zero. Mesmo assim existem resíduos de rendering, bordas, inclinação do corpo e deriva de encoders. Não foi estimada a covariância da odometria; os zeros nas mensagens são campos não estimados, não incerteza comprovadamente nula.

O mapa mostra os retornos obtidos ao longo deste percurso. Superfícies ocultas ou fora do alcance podem não aparecer, e ausência de pontos não estabelece espaço livre. Não houve SLAM, fechamento de laço, correção global da deriva, construção de OccupancyGrid ou validação em robô físico. As proteções para dados inválidos, regressão temporal e falta de TF foram revisadas no código; esta rodada não injetou deliberadamente essas falhas.

## Evidências, arquivos e reprodução

Execução selecionada: `attempts/20261018T203622Z`. A simulação foi encerrada, com parada física observada; os processos criados foram encerrados e a limpeza foi registrada. As três mensagens ROS iniciais de encoder/odometria/TF/relógio e as duas de truth antecederam a recepção do coletor. Os registros nativos preservam a integração desde a origem, e todos os instantes utilizados pelos scans foram conferidos.

- [Pontos acumulados em CSV](resultados/points_odom.csv): tempo, scan_id, índice do raio, ângulo, distância, coordenadas locais, odom e referência real. As colunas truth são apenas de avaliação.
- [Trajetória](resultados/trajectory.csv), [crescimento do acumulado](resultados/coverage.csv), [resumo](resultados/summary.json) e [geometria](resultados/geometry.json).
- [Origem de odom](resultados/odom_origin.json), [configuração efetiva do sensor](resultados/sensor_config.json), [retornos extremos](resultados/outlier_diagnostics.json) e [auditoria estruturada](AUDITORIA_INDEPENDENTE.json).
- Registros brutos, código executado, mundo, respostas e logs: `attempts/20261018T203622Z`. `scans.jsonl`, `scan_transforms.jsonl`, `scan_filtering.jsonl`, odometria, TF, relógio, comandos, registros nativos de sensores/encoders e truth permitem reconstruir os resultados.
- `scripts/run_mapping.py` inicia o ambiente isolado; `odom_driver.py` faz a interface nativa/odom/TF; `map_collector.py` acumula pontos; `reactive_controller.py` conduz o robô; `summarize_mapping.py` consolida as métricas.
- `audit_mapping.py` faz a conferência independente, sem iniciar simulador. `build_plot_manifest.py` associa arquivos e hashes às figuras; `plot_mapping.py` gera PNG/SVG.
- [Proveniência](resultados/provenance_checks.json) e [limpeza de processos](resultados/process_cleanup.json).

Reprodução no Ubuntu/WSL já instalado:

```bash
source /opt/ros/jazzy/setup.bash
cd '/mnt/c/Users/andre/Desktop/MestradoPUC/lidar_odom_2026-10-18'
python3 scripts/run_mapping.py
python3 scripts/summarize_mapping.py
python3 scripts/diagnose_surface_outliers.py
python3 scripts/finalize_documentation.py
python3 audit_mapping.py
python3 build_plot_manifest.py
python3 plot_mapping.py plot_manifest.json
```

O runner cria uma nova pasta de tentativa e atualiza a seleção. Uma nova execução exige rever métricas, diagnóstico, auditoria e hashes antes de emitir outro registro; não basta reutilizar este relatório.

## Continuidade das aulas

**Estado técnico atual: 6 práticas executadas e 5 pendentes.** Próxima: controle de posição PID no TurtleBot3. Depois: Fuzzy, combinação PID/Fuzzy com obstáculos, detecção de objetos e rota de quatro metas com Nav2. Esta atualização sucede os estados 5/6, 4/7, 3/8 e 2/9 preservados como histórico.

Registro da disciplina isolada de Sistemas Robóticos Inteligentes. Execução técnica documentada; entrega ao professor/AVA e aprovação acadêmica não comprovadas.
