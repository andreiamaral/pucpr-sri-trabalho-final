# A04-2 — auditoria independente da acumulação LiDAR em odom

**Parecer: aprovado tecnicamente no escopo ensaiado, com 46 de 46 verificações satisfeitas.** A execução auditada é `attempts/20261018T203622Z`, indicada em [selected_run.json](resultados/selected_run.json). As verificações confirmam a conversão e a rastreabilidade dos dados; os pontos extremos de medição descritos abaixo permanecem no conjunto.

O recálculo está em [audit_mapping.py](audit_mapping.py). Pode ser reproduzido com `python audit_mapping.py` nesta pasta, sem iniciar ROS ou Webots. Usa somente a biblioteca padrão de Python e não importa funções do executor. O [relatório JSON](AUDITORIA_INDEPENDENTE.json) preserva `all_passed=true`, `check_count=46`, `failed_count=0`, métricas, diagnósticos dos extremos e 88 hashes de fontes.

## Dados e trajetória conferidos

| Evidência | Quantidade observada |
|---|---:|
| Aquisições nativas e scans únicos recebidos | 363 |
| Raios brutos, 360 por scan | 130.680 |
| Pontos finitos válidos acumulados | 108.842 |
| Raios descartados por +Inf | 21.838 |
| Mensagens duplicadas ou scans sem TF válida | 0 |
| Pares nativos de encoders e amostras nativas de truth | 1.818 de cada |
| Mensagens ROS de odometria, TF dinâmica e relógio | 1.815 de cada |
| TF estática base → LiDAR | 1 |
| Células XY de 0,10 m tocadas pelos pontos | 384 |

Cada aquisição ocorreu uma vez na fase de 100 ms registrada, entre 0,1 e 36,3 s simulados. Todos os 363 scans têm odometria, TF, relógio e truth no seu timestamp. A chave de aquisição e o par `(scan_id, beam_index)` são únicos, e o balanço entre raios válidos e descartados fecha integralmente. As 384 células são uma medida de distribuição dos pontos; não representam uma grade de ocupação com espaço livre/inexplorado.

O robô percorreu **4,650323 m**, com deslocamento líquido de **4,222307 m** e variação de orientação de aproximadamente **1,004103 rad** entre os extremos. A maior mudança de posição entre amostras de 20 ms foi 0,003002 m, coerente com movimento contínuo. Os registros mostram giros, retomadas de avanço e parada final. No último meio segundo, a maior velocidade XY observada foi aproximadamente `1,77 × 10⁻⁷ m/s`. Nenhum dos contatos registrados incidiu nos volumes dos seis obstáculos; foram preservados 9.090 pontos de contato de apoio/outros contatos.

As primeiras três mensagens ROS de encoder/odometria/TF/relógio antecedem o início de recepção do coletor, e as primeiras duas mensagens ROS de truth não foram recebidas. As séries **nativas completas** preservam a inicialização em 0,02 s, permitindo reconstruir a origem e todos os incrementos. Essa diferença de contagem não atinge nenhum scan, pois o primeiro é de 0,1 s.

## Geometria, encoders e TF

Os seis obstáculos foram reconferidos contra as dimensões e posições dos objetos visuais e de colisão no mundo executado. O modelo é o Burger oficial, com extrínseca `base_link → lidar_link = (−0,03; 0; 0,173) m`, diferente do robô didático de quatro rodas da A04-1.

A integração foi recalculada a partir de **todos os pares de encoders nativos**, usando a identidade alternativa de arco por direção no ponto médio e fator sinc. O raio de 0,033 m, a separação geométrica de 0,16 m e o multiplicador 1,112 conferem com o YAML oficial instalado preservado. A separação efetiva de 0,17792 m foi aplicada à estimativa; não foi ajustada a partir dos resultados deste ensaio.

O maior desvio entre o recálculo e os estados de odometria foi `4,44 × 10⁻¹⁶`. A composição `T_odom_base × T_base_lidar` foi conferida em cada timestamp do scan. Nenhuma consulta usou a TF mais recente em substituição ao instante de aquisição. O maior erro ao recalcular as coordenadas locais e em odom dos **108.842 pontos** foi `1,83103 × 10⁻¹⁵ m`, abaixo do limite diagnóstico de `1e−9 m` definido no método.

Os ângulos recebidos coincidem, com a representação float32 do ROS, com os centros de pixel do motor Webots: `angle_min=FOV/2−FOV/(2N)` e `angle_increment=−FOV/N`. O scan foi tratado como snapshot fixed com `time_increment=0`. Os índices originais foram preservados após o descarte de +Inf, e as distâncias não foram substituídas pelo alcance máximo.

O truth foi usado separadamente para avaliação, incluindo a matriz de orientação 3D e a altura reais. A odometria permaneceu planar e sem correção por truth. Ao final, o desvio da estimativa foi **0,024640 m** em posição e **0,015592 rad** em yaw; portanto, ruído configurado zero não implica ausência de deriva. O coletor experimental também exige o truth no mesmo tempo para produzir as colunas de referência; isso é uma condição de pareamento da avaliação, não uma fonte das coordenadas em odom.

## Distância às superfícies e contraprova

A métrica principal abaixo é a **menor distância euclidiana XY até o contorno de qualquer uma das seis caixas/ paredes conhecidas**. Ela não verifica ocupação de espaço livre nem garante associação ao primeiro objeto atingido pelo raio.

| Projeção dos mesmos raios válidos | Mediana | P95 | Máximo |
|---|---:|---:|---:|
| Nuvem em odom | 0,006927 m | 0,027959 m | 0,550895 m |
| Referência independente com truth 3D | 0,000314 m | 0,024887 m | 0,550939 m |
| Sensor fixado na pose inicial, ignorando o movimento | 0,427746 m | 1,317463 m | 1,918231 m |

A contraprova usa os mesmos raios e mantém a extrínseca inicial: `(x_lidar−0,03; y_lidar)`, seguida do alinhamento inicial com world. No JSON ela se chama `sensor_anchored_initial`, e corresponde à definição usada na figura. O campo `untransformed_local` do resumo do executor mede coordenadas locais puras e tem outra definição; seus valores não devem ser usados como se fossem os da linha acima.

A auditoria também separa scans no início, com orientação alterada, em posição deslocada e no final. No primeiro scan, a nuvem correta e a contraprova coincidem, pois ainda não houve movimento. Após o deslocamento, a diferença cresce, evidenciando o efeito da transformação temporal para odom sem modificar os dados medidos.

## Investigação dos pontos extremos

Na referência com truth, **20 de 108.842 pontos têm residual de contorno acima de 5 cm**, e **seis acima de 10 cm**. Na nuvem odom são 22 acima de 5 cm e seis acima de 10 cm. Nenhum deles foi removido ou corrigido a posteriori.

O máximo de 0,550939 m ocorre em `scan_00035`, tempo **3,6 s**, raio **315**. A distância medida é 1,354102 m, entre vizinhos de 0,560812 m e 2,145257 m. O ponto projetado com truth fica aproximadamente em `(−0,558958; −0,949061; 0,169971) m` no mundo. O raio ideal passa junto à borda da barreira lateral e intercepta a parede inferior a 2,140196 m. O segundo maior residual aparece em 3,5 s, raio 314, também ao lado de um salto de profundidade.

Os valores são reproduzidos diretamente a partir do scan e permanecem praticamente iguais com truth: não resultam de erro na fórmula TF ou da deriva de odometria. Os timestamps foram pareados, e as alturas dos pontos estão dentro da faixa vertical dos obstáculos, sem explicar a discrepância de 55 cm. O padrão é **compatível com um artefato de representação/renderização próximo de descontinuidades de profundidade**, mas este ensaio não prova o mecanismo causal. A origem específica do extremo permanece uma limitação da medição simulada.

Há ainda uma métrica distinta: diferença entre a distância medida e a **primeira interseção analítica raio/caixa em 3D**, usando o truth do sensor. Sua mediana foi 0,000510 m, P95 de 0,032032 m e máximo de **3,341101 m**. Esse máximo ocorre em outro ponto: `scan_00058`, 5,9 s, raio 201. O ponto medido fica a apenas 0,000536 m da borda da caixa frontal, mas o raio ideal a tangencia por fora e alcança a parede distante. Em bordas, uma pequena mudança angular pode trocar o primeiro objeto interceptado. Por isso, o máximo de primeira interseção não pode ser apresentado como o máximo de distância ao contorno do mapa.

Os 12 maiores casos de cada métrica, seus vizinhos, posições, direções e interseções estão preservados no JSON para revisão futura.

## Limites do parecer

Os resultados demonstram acumulação temporal em odom durante movimento físico **simulado**, com encoders, montagem explícita e três tipos de confronto: recálculo matemático, truth independente e contraprova sem compensação de movimento. Não constituem SLAM, fechamento de laço, localização global, validação em hardware ou mapa de ocupação.

O ruído LiDAR foi configurado em zero, mas o rendering, a projeção cilíndrica, a precisão da imagem de profundidade, a inclinação da base e a odometria introduzem desvios. Não se testou uma varredura física sequencial com compensação por raio. As proteções contra encoders inválidos, tempo regressivo, metadados inválidos e ausência de TF foram revisadas no código executado; esta coleta não injetou essas falhas. Os descartes +Inf e a parada final foram efetivamente observados.

Nenhuma simulação foi repetida por esta auditoria, e os arquivos brutos e scripts do executor permaneceram intactos. Aprovação técnica deste escopo não equivale a entrega ou aprovação acadêmica.
