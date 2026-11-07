# A04-1 — auditoria independente da árvore TF

**Parecer: aprovado tecnicamente no escopo ensaiado, com 50 de 50 verificações satisfeitas.** A execução selecionada é `attempts/20261018T202027Z`, indicada em [selected_run.json](resultados/selected_run.json). Não foram encontrados defeitos materiais pendentes na geometria, árvore ou consultas examinadas.

O recálculo reproduzível está em [audit_tf.py](audit_tf.py), e os resultados completos, verificações e 31 hashes das fontes estão em [AUDITORIA_INDEPENDENTE.json](AUDITORIA_INDEPENDENTE.json). O auditor utiliza somente a biblioteca padrão de Python, com matrizes homogêneas 4×4, sem importar o controlador do experimento nem suas funções de quaternion. Pode ser repetido com `python audit_tf.py` nesta pasta; não inicia ROS ou Gazebo.

## Dados efetivamente conferidos

| Pose observada da base | Posição em world (m) | Yaw | Tempo da consulta | Consultas |
|---|---|---:|---:|---:|
| Inicial planar | (0; 0; 0,16) | 0° | 1,25 s | 56 |
| Transladada | (1; −0,5; 0,16) | 0° | 1,65 s | 56 |
| Transladada e girada | (1; −0,5; 0,16) | 90° | 2,05 s | 56 |

São oito frames e sete arestas: `world → base_link` e seis filhos diretos de `base_link`. As 56 consultas por pose cobrem todos os pares ordenados distintos entre os oito frames; total de **168 consultas**. Foram lidos **47 lotes brutos de poses**, **41 mensagens TF dinâmicas**, **uma mensagem TF estática com seis transformações** e **1.915 mensagens de relógio**. A contagem de 41 TF capturadas coincide com os 41 envios registrados.

Os deslocamentos dos seis filhos coincidem com as duas páginas do professor e com os elementos `link/pose` do SDF. Os seis joints são fixos. O frame do modelo e `base_link` são coincidentes tanto no arquivo quanto nos dados observados pelo PosePublisher. Isso justifica republicar a pose observada do modelo como `world → base_link`. Todos os 41 registros dinâmicos correspondem à observação do simulador no mesmo carimbo.

Os frames de roda mantêm RPY zero. A rotação de 90° do cilindro aparece apenas na geometria visual da roda e não altera o seu frame de montagem. As posições dos links em todos os 47 lotes brutos também foram confrontadas com os offsets exigidos; a maior diferença foi aproximadamente `1,11 × 10⁻¹⁶` na matriz homogênea.

## Resultado do recálculo

| Medida independente | Maior erro observado |
|---|---:|
| Translação das 168 consultas | `3,55445 × 10⁻¹⁶ m` |
| Elementos das matrizes de rotação das consultas | `0` |
| 168 produtos de transformação por sua inversa | `1,50990 × 10⁻¹⁶` |
| 168 transformações de ida e volta de um ponto não nulo | `2,37144 × 10⁻¹⁶ m` |
| 1.008 composições envolvendo três frames distintos | `2,22045 × 10⁻¹⁶` |

O ponto usado na conferência de ida e volta foi `(0,37; −0,23; 0,41)` m. As matrizes foram reconstruídas a partir da base **observada** e dos offsets transcritos do enunciado. Todos os quaternions são finitos, unitários e representam rotações próprias; a comparação matricial respeita a equivalência de sinais `q` e `−q`.

Como conferência concreta do sentido da rotação, na pose com yaw de 90° a roda dianteira esquerda fica em `(0,86; −0,32; 0,13)` m no mundo, e a dianteira direita em `(1,14; −0,32; 0,13)` m. A transformação inversa `base_link ← world` tem translação aproximada `(0,5; 1; −0,16)` m, evidenciando que a inversa exige também rotacionar a translação.

O executor adotou limites de `1e−8 m` e `1e−7 rad` para suas próprias comparações. Esta auditoria aplicou `1e−9 m` para distâncias e `1e−9` para erro máximo dos elementos matriciais; essas grandezas não são intercambiáveis. Os erros medidos estão abaixo de ambos os conjuntos pertinentes de critérios. Os limites são escolhas de conferência numérica da prática, não tolerâncias impostas pelo professor.

## Relógio, persistência e rastreabilidade

As consultas usaram explicitamente os três carimbos simulados de 1,25, 1,65 e 2,05 s, sem recorrer a `Time(0)`. Em cada pose, o carimbo da observação, da consulta, do resultado retornado e da amostra `/clock` registrada coincide. Nenhuma comparação mistura época de parede com segundos simulados.

Há lacunas intermediárias na gravação de `/clock` durante chamadas bloqueantes do serviço. Por exemplo, sete carimbos dos lotes de pose não aparecem individualmente no arquivo de relógio. Isso está enumerado no JSON e impede tratar o arquivo como captura de todos os ticks. Os três instantes efetivamente utilizados nas consultas estão presentes e foram conferidos separadamente.

O consumidor tardio foi criado cerca de 0,999713 s após a recepção inicial da mensagem estática e recebeu as mesmas seis transformações em aproximadamente 0,000798 s de parede. Não houve nova chamada de publicação estática. O ensaio demonstra persistência para um novo endpoint assinante no mesmo processo; não mede rede remota nem reinício de máquinas.

Os snapshots executados, SDF e cópias de resultados conferem com seus hashes e dados originais. Os campos e valores do CSV coincidem com o JSON. A primeira tentativa, `attempts/20261018T201734Z`, foi preservada: tinha 168 consultas numericamente aprovadas, mas apenas 40 das 41 mensagens dinâmicas foram gravadas antes do fechamento. O executor passou a interromper novas publicações após as consultas e a processar os callbacks restantes por 0,3 s; a repetição selecionada registra todas as 41 mensagens. A alteração entre os snapshots foi revisada e não modifica offsets ou cálculos.

## Limites

O SDF representa um **modelo didático estático** com visuais e frames: não contém sensores LiDAR ativos, volumes de colisão ou juntas de roda em movimento. O plano Z=0 é uma referência geométrica; esta prática não valida contato físico com o chão. As três poses foram impostas por serviço para testar transformações, sem condução do robô entre elas.

As consultas comprovam relações de montagem, composição e inversão em três poses planares. Não comprovam navegação, odometria, SLAM, mapeamento A04-2, dinâmica das rodas, comportamento em roll/pitch não nulos ou interpolação física através dos saltos de pose. A validade do footprint fixo limita-se às condições planares descritas no [método e critérios](METODO_E_CRITERIOS.md).

Nenhum dado ou script do executor foi alterado pelo auditor, e nenhuma simulação foi repetida por esta auditoria. Este parecer técnico não equivale a entrega ou aprovação acadêmica.
