# A06-1 — Detecção customizada com YOLO12n

**Estado deste documento:** execução concluída. Foram executados o ensaio inicial de uma época, o fine-tuning independente de 20 épocas na RTX 5080 Laptop GPU e a avaliação das 141 imagens de teste retidas. Pesos, predições brutas, contagens, parâmetros, logs e verificações estão preservados. Os identificadores das execuções usam UTC em 19/10/2026; no fuso America/Sao_Paulo, ocorreram na noite de 18/10/2026.

## Relação com a aula

SRI6, páginas 18–20, apresenta a prática com YOLO12 e as curvas de confiança, precisão, recall e PR. A Aula6-2 demonstra um detector Chave/Tomada, mas o conjunto utilizado naquela demonstração não está disponível nos materiais consultados e não foi confirmada uma rubrica que obrigue essas duas classes. Esta prática adapta o fluxo a um conjunto público, Construction-PPE, sem contas Roboflow, webcam ou imagens pessoais.

A implementação carrega **pesos COCO pré-treinados** `yolo12n.pt`, em vez de instanciar somente a arquitetura YAML. O fine-tuning usa classes customizadas e a seleção de checkpoint depende apenas da validação. Não é treinamento desde o início nem reprodução exata das condições da webcam da aula.

## Dataset, preservação e revisão anterior ao treino

O [Construction-PPE oficial](https://docs.ultralytics.com/datasets/detect/construction-ppe/) declara licença AGPL-3.0 e fornece imagens, caixas YOLO e onze classes: helmet, gloves, vest, boots, goggles, none, Person, no_helmet, no_goggle, no_gloves e no_boots. A fonte YAML, a documentação consultada, o ZIP e os arquivos extraídos estão preservados, com URL e SHA-256 em `resultados/download_manifest.json` e `extraction_manifest.json`.

O ZIP contém 1.416 imagens, com 1.132 de treino, 143 de validação e 141 de teste. A primeira inspeção conferiu bytes, pixels RGB decodificados, dimensões, rótulos, limites das caixas e famílias de nomes. Não foram encontradas duplicatas exatas, caixas inválidas ou fora da imagem. Isso não bastou para demonstrar independência visual: a revisão perceptual posterior encontrou imagens quase iguais e cenas fortemente relacionadas entre treino e teste.

Antes de qualquer execução de modelo foram retiradas **apenas da lista de treino**:

| Imagens de treino | Motivo | Imagem relacionada no teste |
|---|---|---|
| image42.jpg | quase duplicata ou quadro vizinho | image40.jpg |
| image833.jpg | quase duplicata ou quadro vizinho | image834.jpg |
| image926.jpg | quase duplicata ou quadro vizinho | image927.jpg |
| image78.jpg | exclusão conservadora por correlação de cenário, com diferenças de pose/equipamento | image63.jpg |
| image681.jpg, image690.jpg, image713.jpg | exclusão conservadora por correlação de cenário, com diferenças de pose/equipamento | image708.jpg |

A seleção efetiva tem **1.125 / 143 / 141 imagens** e **9.051 / 1.172 / 1.251 caixas** em treino/validação/teste. Todos os arquivos originais, inclusive os sete excluídos da seleção, continuam preservados. Os onze tipos de objeto estão presentes em todos os splits; a classe no_boots tem somente quatro caixas na validação e 23 no teste, o que limita a estabilidade de métricas por classe.

Essas contagens de caixas correspondem às linhas originais. O carregador do Ultralytics remove em memória uma linha repetida da classe Person em `train/image187.txt` (linhas 1 e 6). Assim, utiliza **9.050 caixas únicas no treino**. A verificação independente, inclusive após conversão para float32, confirmou que validação e teste não têm rótulos duplicados. Os arquivos originais não foram alterados; a diferença está registrada em `resultados/audit_label_duplicates.json`.

`resultados/dataset_manifest_selected.json` é a seleção final v2; `dataset_exclusions.json` registra as decisões e `audit_perceptual_review.json` registra a inspeção independente. A versão inicial de manifesto, listas e protocolo está em `resultados/protocol_history/`. Os parâmetros de treino e os limiares não mudaram na revisão. A seleção das doze imagens para replay ROS foi refeita pelo integrador com o novo hash, mantendo as mesmas imagens de teste.

A triagem de similaridade usa uma heurística perceptual com inspeção visual, não prova exaustiva de ausência de cenas relacionadas. Também não se demonstrou ausência completa de sobreposição com as fontes do pré-treinamento COCO. O teste é retido em relação ao fine-tuning local e não deve ser descrito como inédito para toda a história de dados da rede.

## Ambiente isolado e hardware

O inventário inicial observou NVIDIA GeForce RTX 5080 Laptop GPU, 16.303 MiB, driver 616.92 e compute capability 12.0, visível no Windows e no WSL. Nem `.venv-face` nem o Python global do WSL tinham PyTorch/Ultralytics. Esses ambientes anteriores não foram modificados.

O ambiente novo fica fora do pacote portátil, em `/home/andre/puc_simulators/a06_yolo_runtime_20261018/venv`, Ubuntu 24.04.5/WSL, Python 3.12.3. Versões instaladas: PyTorch 2.9.1+cu128, torchvision 0.24.1+cu128, Ultralytics 8.3.221, NumPy 1.26.4 e OpenCV 4.11.0.86. O venv permite leitura dos pacotes de sistema para a integração ROS Jazzy existente; instalações novas são restritas ao venv. Cache, temporários, fontes dos gráficos e configurações também usam o prefixo isolado.

Os downloads grandes tiveram lentidão e timeouts. Foram retomados por faixas HTTP, com conferência de Content-Range, tamanho e SHA-256 oficial; os parciais e logs anteriores foram preservados. A instalação final usou somente wheels locais, com `--no-index`, sem alterar as versões previstas. Os manifestos estão em `resultados/offline_wheels_manifest.json`, `setup_finish/offline_install_report.json` e nos registros de aquisição. O arquivo `runtime_requirements_lock.txt` preserva as versões efetivamente visíveis no ambiente.

O `pip check` geral retorna onze avisos de pacotes herdados do sistema, como stubs, Jupyter e Flask. A mesma lista aparece no Python de sistema, sem mensagens novas no venv. Uma verificação específica passou em **55 relações de dependência, abrangendo 38 pacotes do detector**. Essa distinção está em `resultados/runtime_dependency_validation.json`; a falha geral foi preservada, sem instalar pacotes alheios à prática nem alegar que o ambiente de sistema está integralmente livre de pendências.

`probe_runtime.py` confirmou a arquitetura compilada `sm_120` e executou uma multiplicação de matrizes float32 em `cuda:0`, com resultado finito. O ensaio inicial também registrou parâmetros do modelo na GPU e memória alocada durante o treino. A configuração e a prova estão em `resultados/environment_ready.json` e nos snapshots de execução.

## Protocolo congelado

O protocolo final está em `resultados/predeclared_protocol.json`, com hashes do peso original e do manifesto selecionado. O ensaio inicial usou uma época de treino+validação para verificar execução e estimar custo; seus pesos foram preservados, mas não utilizados na seleção final. O treinamento completo reiniciou do checkpoint oficial original.

| Parâmetro | Valor |
|---|---|
| Épocas completas | 20, sem parada antecipada |
| Resolução / lote | 416 / 8 |
| Seed | 20261018 |
| Otimizador | SGD, lr inicial 0,01, momentum 0,937, weight decay 0,0005 |
| Warmup | 3 épocas |
| Precisão | float32; AMP desativado |
| Processos de carregamento | 2 |
| Augmentation | mosaic 1, fechamento nas últimas 10 épocas; demais valores explícitos no protocolo e args.yaml |
| Checkpoint final | best.pt segundo fitness nativo da validação |
| Limiar mínimo das predições exportadas | confidence 0,001 |
| NMS | IoU 0,70, por classe, max_det 300 |
| Contagens independentes | confidence ≥ 0,25 / 0,50 / 0,75, matching IoU ≥ 0,50 |

O código não congela intencionalmente o backbone (`freeze=None`). A estrutura efetiva possui 2.570.193 parâmetros, dos quais 2.570.177 são treináveis; os 16 parâmetros da convolução DFL são fixos pela arquitetura. Esses valores estão em `model_training_structure.json`. Os callbacks distinguem épocas de treinamento de uma validação final adicional do pacote, evitando contar 21 épocas quando foram solicitadas 20.

## Avaliação e contratos de dados

O conjunto de teste só entra na avaliação depois de existir o checkpoint final escolhido por validação. Não é usado para ajustar épocas, ganhos do otimizador, arquitetura, confidence ou NMS. As predições pós-NMS são exportadas em pixels da imagem original, com image_path, dimensões, classe, confiança e caixa xyxy; a referência preserva o índice original da predição.

As contagens em cada limiar são calculadas por imagem e classe. Predições são ordenadas por confiança decrescente, com desempate pelo índice original. Cada predição pode receber o GT ainda livre de maior IoU, com desempate pelo índice do GT; aceita-se IoU≥0,50. Uma caixa de classe errada produz FP naquela classe e mantém o FN da classe correta. Denominadores vazios de precisão/recall são registrados como null; o F1 segue sua definição pelas contagens. O módulo `count_detections.py` passou em **26 verificações sintéticas**, preservadas em `resultados/counting_self_test_degenerate.json`; o registro inicial de vinte verificações também foi mantido.

mAP50 e mAP50:95 são métricas nativas do Ultralytics, com versão, all_ap e índices de classes preservados separadamente. As medidas automáticas de precisão/recall/F1 podem corresponder ao ponto de operação selecionado pela curva; não são equiparadas às contagens dos três limiares fixos. As associações independentes ficam em `resultados/contagens/associations.jsonl`, e as tabelas em `metrics.json/.csv`.

## Execuções e resultados medidos

| Etapa | Pasta em attempts/ | Épocas | Tempo de parede medido |
|---|---|---:|---:|
| Ensaio inicial | 20261019T004629Z_smoke | 1 | 43,276 s |
| Treinamento completo | 20261019T004800Z_train | 20 | 230,823 s |
| Avaliação retida e exportação | 20261019T005228Z_evaluate | — | 10,158 s |

Esses tempos são os intervalos das respectivas rotinas registrados pelo executor, sem incluir a preparação do ambiente ou downloads. Não são estimativas de latência por imagem. O treinamento confirmou `cuda:0` para os parâmetros e registrou pico de **1.171.523.072 bytes** de memória CUDA alocada pelo PyTorch; esse contador não representa toda a memória ocupada na placa.

O checkpoint selecionado é `models/fine_tuned_best.pt`, SHA-256 `68770796523e4048db953e429b666ceada66f6363c4293d56a0f82cf8ca58456`. O último checkpoint e o peso COCO original também estão preservados. Os registros `resultados/training_selection.json` e `evaluation_selection.json` ligam pesos e execuções. O teste foi consultado após a seleção por validação, sem novo treino ou ajuste de limiares depois dos resultados.

Nas **141 imagens e 1.251 caixas GT** do teste, o pacote Ultralytics retornou **mAP50 = 0,536412** e **mAP50:95 = 0,265410**. Sua precisão nativa foi 0,645266 e seu recall nativo foi 0,530919; esses valores seguem a agregação e o ponto da curva adotados pelo pacote. As contagens micro com os limiares previamente definidos foram:

| Confidence mínima | TP | FP | FN | Precisão micro | Recall micro | F1 micro |
|---|---:|---:|---:|---:|---:|---:|
| 0,25 | 863 | 316 | 388 | 0,731976 | 0,689848 | 0,710288 |
| 0,50 | 760 | 97 | 491 | 0,886814 | 0,607514 | 0,721063 |
| 0,75 | 502 | 21 | 749 | 0,959847 | 0,401279 | 0,565953 |

Aumentar o limiar reduziu falsos positivos, mas também deixou mais objetos sem detecção. A tabela apresenta os três pontos pré-fixados; não elege um novo limiar a partir do teste. O desempenho por classe é desigual: em confidence 0,25, a classe no_boots teve zero TP e 23 FN. Não se pode inferir desempenho uniforme entre equipamentos, pessoas e classes de ausência de EPI a partir da média global.

A exportação pós-NMS em confidence 0,001 preservou **30.808 predições**, das quais **436 têm área zero**. Sua maior confiança é **0,009439673274755478**, portanto nenhuma entra nas contagens em 0,25, 0,50 ou 0,75. Não foi atribuída causa não demonstrada a essas saídas. O inventário completo está em `resultados/degenerate_predictions.json`, e as predições originais permanecem intactas em `attempts/20261019T005228Z_evaluate/predictions_test.jsonl`.

A primeira tentativa de contagem interrompeu na validação dessas caixas degeneradas. Depois da exportação, o parser foi reparado para aceitar **somente predições** finitas, ordenadas e com área zero, preservando coordenadas e índices. Sua IoU é zero e, se fossem elegíveis pelo limiar, contariam como FP mantendo o FN do GT de área positiva. GT degenerado, coordenadas invertidas e valores não finitos continuam rejeitados. Os testes específicos incluem uma predição de área zero diante de GT positivo, além de caixas com largura, altura ou ambas nulas. Esse reparo de leitura não alterou o modelo, os dados brutos, os limiares ou a seleção do checkpoint.

`resultados/summary.json` passou em nove verificações de conclusão. O verificador de proveniência registrou **87 verificações aprovadas e 3.060 hashes** em `resultados/provenance_checks.json`, cobrindo fontes, dataset, snapshots, pesos e resultados relacionados à execução. A revisão independente possui registros próprios; suas contagens não são somadas às verificações do executor.

## Integração ROS e encerramento

O integrador executou o replay ROS Jazzy separado, referenciado por `ros/selected_run.json`: doze imagens de teste selecionadas por hash antes do treino produziram 78 caixas, uma mensagem com codificação inválida foi rejeitada e doze verificações passaram. A média de 11,04 ms corresponde ao intervalo de predição sincronizada naquele nó e naquele lote de replay, não ao tempo completo do caminho ROS nem à rotina de avaliação acima. As três aplicações do replay terminaram com código zero e seus grupos foram verificados como ausentes.

`resultados/process_cleanup.json` confirmou, em 19/10/2026 às 00:56:35 UTC, ausência dos processos próprios de preparação e execução do modelo. Os PIDs registrados do ensaio inicial, treino e avaliação já não existiam. A conferência leu `/proc` e argumentos específicos dos scripts; não encerrou processos de outros trabalhos. Downloads interrompidos, tentativas anteriores e logs de instalação permanecem preservados.

## Organização e reprodução

- `scripts/`: aquisição segura, inventário, seleção, protocolo, treino/avaliação, contador e verificadores.
- `datasets/original/`: imagens/rótulos extraídos preservados; listas train/val/test.txt selecionam arquivos sem duplicá-los.
- `models/`: peso original, checkpoint selecionado e último checkpoint preservados.
- `attempts/`: uma pasta por execução, com snapshots, parâmetros, tempos, logs nativos e status de sucesso/falha.
- `resultados/`: inventários, revisões, hashes, métricas e diagnóstico do ambiente.
- `ros/`: replay executado separadamente pelo integrador, sem câmera física.

O ZIP original permanece em `datasets/construction-ppe.zip`, SHA-256 `bef8dcb599aa4e9d9f5e602cb6fa7143d3c84d7f6a0ff40463d7f2a4c2632ccc`. Uma proposta de realocação foi rejeitada pela revisão automática por incluir remoção da cópia original; ela não foi executada. A alternativa adotada preserva o ZIP local e o exclui somente da sincronização portátil, que inclui o dataset extraído e seus manifestos. Venv/cache não entram em Obsidian ou MestradoPUC.

Para nova reprodução, trabalhe em uma nova pasta e preserve os resultados anteriores. Depois de preparar o runtime e conferir a seleção, os modos de `run_detection.py` são `declare`, `smoke`, `train` e `evaluate`, nessa ordem. O contador recebe explicitamente manifesto, predições, split e diretório de saída. A prática é educacional; não certifica detecção de conformidade, ausência de risco ocupacional nem desempenho em câmeras e ambientes diferentes.
