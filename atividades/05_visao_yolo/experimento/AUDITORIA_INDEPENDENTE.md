# Auditoria independente — A06-1

**Parecer aprovado para o escopo didático executado: 42/42 verificações, zero falhas.** O [JSON do parecer](AUDITORIA_INDEPENDENTE.json) registra os resultados, métricas e 128 hashes de fontes; o [log](audit_run.log) corresponde à execução final. O recálculo ocorreu depois de congelados os resultados, as figuras e o README_EXECUCAO. Não foi feita nova inferência, treinamento ou alteração dos dados pelo auditor.

A aprovação significa que o fluxo foi executado e que os registros e cálculos conferem. Não significa desempenho suficiente para segurança industrial: há omissões expressivas, inclusive zero acertos em `no_boots` no limiar 0,25.

## Dados conferidos antes de qualquer execução do modelo

O recálculo independente leu os 1.416 arquivos de imagem e os respectivos rótulos. SHA-256 dos bytes, hash dos pixels RGB decodificados, dimensões e caixas coincidem com o inventário. Todos os rótulos têm classe válida e coordenadas finitas; não foram encontradas caixas fora da imagem. As contagens originais são 1.132/143/141 imagens e 9.098/1.172/1.251 caixas em treino/validação/teste. Não há duplicatas exatas de bytes, pixels ou prefixo dos nomes.

A triagem perceptual identificou um problema que os hashes exatos não revelavam. Um dHash horizontal de 256 bits, calculado sobre a imagem em cinza reduzida para 17×16, produziu dois candidatos entre splits com distância até 6. Uma única ampliação para até 16 produziu sete candidatos, todos inspecionados visualmente. Três são quadros muito próximos; quatro compartilham cenário, embora mudem pose/equipamento. Foram excluídos conservadoramente sete arquivos somente da lista de treino, antes de qualquer inferência ou treino. Os originais, a validação e o teste foram preservados.

| Treino excluído | Teste preservado | Distância dHash | Evidência visual |
|---|---|---:|---|
| image833.jpg | image834.jpg | 2 | Quadro quase igual |
| image926.jpg | image927.jpg | 6 | Quadro próximo, pequena mudança de pose |
| image78.jpg | image63.jpg | 9 | Mesmo cenário, pose/equipamento diferentes |
| image42.jpg | image40.jpg | 10 | Quadro próximo |
| image681.jpg | image708.jpg | 15 | Cenário relacionado, pose/equipamento diferentes |
| image690.jpg | image708.jpg | 15 | Cenário relacionado, pose/equipamento diferentes |
| image713.jpg | image708.jpg | 15 | Cenário relacionado, pose/equipamento diferentes |

A seleção efetiva contém **1.125 treino / 143 validação / 141 teste**, com **9.051 / 1.172 / 1.251 caixas**, respectivamente. As três listas de arquivos usadas pelo carregador foram comparadas ao manifesto efetivo e conferem exatamente. O manifesto/protocolo inicial permanece como versão não executada. Não foi feita revisão visual exaustiva nem separação por sessões: a triagem aplicada não garante independência das cenas, tampouco ausência de sobreposição com o pré-treinamento COCO.

Há uma diferença entre linhas originais de rótulo e caixas efetivamente carregadas: o smoke revelou a repetição das linhas 1 e 6 de `train/image187.txt`, classe `Person`. O recálculo de todos os rótulos dos três splits, incluindo arredondamento IEEE754 float32 sem usar NumPy/Ultralytics, confirmou **somente essa duplicata**. A biblioteca a remove em memória: **9.050 caixas únicas no treino**, mantendo 1.172 na validação e 1.251 no teste. Os arquivos permanecem intactos. [Evidência](resultados/audit_label_duplicates.json).

Evidências: [recálculo dos arquivos](resultados/audit_dataset_pretraining.json), [triagem reproduzível](audit_data_similarity.py), [sete candidatos](resultados/audit_perceptual_candidates_d16.json), [decisões visuais](resultados/audit_perceptual_review.json), [manifesto efetivo](resultados/dataset_manifest_selected.json).

## Verificação executada

[audit_detection.py](audit_detection.py) recalculou associação gulosa por imagem/classe, confiança decrescente, IoU ≥ 0,50 e limiares de confiança inclusivos 0,25/0,50/0,75. Conferiu todos os pares/IoUs, índices FP/FN, suporte e TP/FP/FN/P/R/F1 em cada classe e no agregado micro, nas 141 imagens do teste. Os resultados coincidem com as associações exportadas pelo executor. Não importa o código do executor, não carrega pesos e não executa modelo. A decodificação das imagens utiliza Pillow; a matemática das caixas usa a biblioteca padrão.

AP50 e AP50:95 são métricas nativas Ultralytics, com conferência das dimensões/classes/IoUs e médias da matriz exportada. Não foram recalculadas independentemente. O ponto automático de P/R/F1 da biblioteca e sua média por classe diferem das contagens micro nos três limiares fixos.

O replay foi conferido como integração real de mensagens com 12 imagens do teste escolhidas previamente por hash, preservação de pixels/cabeçalhos, inferência CUDA e rejeição de uma codificação inválida. A decodificação independente das imagens para BGR também coincidiu com os hashes dos pixels publicados e recebidos. Reapresentar as mesmas imagens em ROS não constitui novo conjunto de teste nem câmera ao vivo.

## Execução e métricas verificadas

O treino principal `20261019T004800Z_train` completou 20 épocas, seguidas de uma validação final separada: **230,823 s**, parâmetros em `cuda:0`, memória CUDA registrada por época, RTX 5080 Laptop GPU. Foram treináveis **2.570.177 de 2.570.193 parâmetros**; somente os 16 parâmetros DFL ficaram fixos. Os argumentos resolvidos de `training/args.yaml` também foram lidos e correspondem ao protocolo: SGD, 416 pixels, lote 8, seed 20261018, AMP desativado e augmentations declaradas. Não foi treinamento apenas da última camada.

O maior fitness de validação no histórico foi **0,28196, época 20**. A seleção usou validação, antes da avaliação de teste `20261019T005228Z_evaluate`; hashes do checkpoint original, best/last e suas cópias conferem. O teste não determinou nova sintonia ou limiar.

Resultados independentes para **141 imagens / 1.251 caixas anotadas**, agregação micro:

| Confiança mínima | TP | FP | FN | Precisão | Recall | F1 |
|---:|---:|---:|---:|---:|---:|---:|
| 0,25 | 863 | 316 | 388 | 0,731976 | 0,689848 | 0,710288 |
| 0,50 | 760 | 97 | 491 | 0,886814 | 0,607514 | 0,721063 |
| 0,75 | 502 | 21 | 749 | 0,959847 | 0,401279 | 0,565953 |

A tabela descreve o compromisso entre FP e omissões nos limiares fixados previamente, sem escolher um limiar de implantação a partir do teste. Por classe em 0,25, `no_helmet` teve 8 TP/32 FN; `no_goggle`, 2 TP/31 FN; `no_gloves`, 8 TP/50 FN; `no_boots`, **0 TP/0 FP/23 FN** — precisão indefinida, recall e F1 iguais a zero. As métricas de todas as classes e limiares estão no JSON, incluindo os resultados fracos.

Métricas nativas verificadas quanto à consistência da matriz: **mAP50 = 0,536412; mAP50:95 = 0,265410**. AP50 não nula de uma classe e ausência de TP em confiança 0,25 não são contraditórias: AP percorre outros pontos de confiança. Não equiparar esses valores nativos ao matching guloso independente ou à sua agregação micro.

As **30.808 predições pós-NMS** em confiança mínima 0,001 permanecem no raw. O recálculo encontrou **436 caixas de área zero**, confiança máxima **0,0094396733**; nenhuma passa 0,25, 0,50 ou 0,75. Elas não foram apagadas: IoU zero e FP caso passassem um limiar. A aceitação de área zero aplica-se somente a previsões não invertidas, nunca a GT. A correção do parser não mudou modelo, predições, limiares ou contagens finais.

O replay `ros/attempts/20261019T005304Z` publicou 12 imagens válidas e uma mensagem com codificação inválida. Entregou **78 caixas**, rejeitou a mensagem inválida sem caixas/imagem anotada e preservou pixels, dimensões, frame e timestamps. Três processos distintos finalizaram com código zero, com grupos registrados como ausentes. A duração medida da chamada de predição, após warmup e sincronização CUDA, foi **8,742–13,303 ms, média 11,043 ms** nas 12 imagens; não mede câmera, rede, pipeline completo nem throughput sustentado.

Os hashes registrados dos três gráficos e de suas entradas conferem. O [README_EXECUCAO](README_EXECUCAO.md) foi lido e descreve corretamente treino/teste, duplicatas, predições degeneradas, resultados e limitações. README e nota finais de integração não foram usados como fontes, evitando dependência circular do próprio parecer.

## Ambiente e reprodução da auditoria

Versões de treino/teste: PyTorch 2.9.1+cu128, CUDA 12.8, Ultralytics 8.3.221. O relatório de dependências registra **55 relações aprovadas e 38 pacotes visitados**, com a mesma lista de **11 avisos herdados** no Python de sistema e no venv; ambos os `pip check` gerais retornaram código 1, sem avisos novos. Foi conferida a consistência desse relatório e a execução efetiva do detector; não se declara que todos os pacotes herdados estão sem pendências.

Para repetir somente a auditoria, use Python com Pillow e execute `python audit_detection.py` nesta pasta. Isso lê os dados/artefatos presentes e sobrescreve somente o JSON do parecer; não treina nem faz inferência. O script de triagem perceptual é separado e não é reexecutado pelo auditor final. Para uma nova execução de modelo em outro computador/pasta, é necessário preparar o runtime e ajustar os caminhos de dados antes de declarar um novo protocolo; os caminhos absolutos históricos são evidência da execução original.

## Limitações que devem permanecer no resultado

As contagens são relativas às anotações disponíveis, sujeitas a omissões, ambiguidades e ruído. A classe `no_boots` tem apenas **4 caixas na validação e 23 no teste**; variações de poucos acertos alteram bastante suas métricas. A remoção de sete treinos relacionados reduz o vazamento identificado, mas não transforma o teste em avaliação de novas obras/sessões. Treino curto, uma configuração e um split não comprovam generalização universal. As classes `none` e `no_*` são rótulos do dataset, sem interpretação de conformidade real de trabalhadores.

Escopo da aula: prática aberta SRI6 pp.18–20; a demonstração Chave/Tomada orienta o procedimento, sem dataset ou número de épocas obrigatórios confirmados. A execução local adapta esse procedimento para Construction-PPE; não conclui MediaPipe, segmentação, seguimento de pessoa, câmera física ou decisão industrial de segurança. [Método e fontes](METODO_E_CRITERIOS.md).
