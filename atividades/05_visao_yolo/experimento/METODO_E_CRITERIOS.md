# A06-1 — Detecção com YOLO12n, adaptação e avaliação retida

Método preparado em 18/10/2026, antes do treinamento desta prática. As [páginas 18](fontes/SRI6-pagina-018.png) e [19 de SRI6](fontes/SRI6-pagina-019.png) abrem a prática e apontam a documentação YOLO12. A [página 20](fontes/SRI6-pagina-020.png) apresenta precisão, recall, F1, curvas por confiança e AP/mAP. Não há nessas páginas um dataset obrigatório, metas numéricas ou número de épocas.

A [nota consultada da Aula 6-1](fontes/Aula6-1-nota-consultada.md.txt) descreve inferência, saídas de caixas/classes/confianças e assinatura ROS de resultados. A [nota da Aula 6-2](fontes/Aula6-2-nota-consultada.md.txt) registra a demonstração Chave/Tomada: coleta, anotação, divisão, treino, best.pt e teste no ROS. Ela também registra encerramento sem tarefa formal confirmada. As notas são sínteses de transcrição e revisão visual anterior, com limites de cobertura preservados; esta rodada não equivale a rever cada frame dos vídeos.

Esta execução adapta o procedimento para dados públicos: inferência com YOLO12n, fine-tuning curto, seleção por validação e avaliação final em teste retido. Dataset, duração e critérios são escolhas do experimento, sem atribuí-los ao professor. A demonstração Chave/Tomada, MediaPipe, seguimento de pessoa, segmentação, câmera ao vivo e controle físico não são declarados executados aqui.

## Dados e proveniência

Escolha: **Construction-PPE**, publicado pela Ultralytics e atribuído a Mrunmayee Dalvi, Niyati Singh, Sahil Bhingarde e Ketaki Chalke. A documentação informa 1.416 imagens, separadas em 1.132 treino, 143 validação e 141 teste, com 11 classes e licença AGPL-3.0 explicitamente atribuída ao dataset. Essas contagens serão verificadas no arquivo efetivamente baixado. [Dataset e atribuição](https://docs.ultralytics.com/datasets/detect/construction-ppe/), [YAML oficial](https://raw.githubusercontent.com/ultralytics/ultralytics/main/ultralytics/cfg/datasets/construction-ppe.yaml).

Preservar nomes/IDs originais, inclusive `none`, `Person` e classes `no_*`. São rótulos das anotações do conjunto; suas predições não serão interpretadas como decisão confiável de conformidade, risco ou segurança de um trabalhador. A tarefa é detecção de categorias/caixas, sem identificar indivíduos, inferir atributos pessoais ou usar fotos privadas. Não são necessários webcam, contas ou credenciais.

African Wildlife foi considerado, mas sua [documentação oficial atual](https://docs.ultralytics.com/datasets/detect/african-wildlife/) informa que a fonte original não especifica licença. Não presumir que o cabeçalho AGPL de um YAML licencie automaticamente todas as imagens. COCO8/128 também não serão apresentados como teste inédito de um modelo pré-treinado em COCO.

O manifesto deve registrar URL, hash do arquivo baixado, imagem/label, split original e efetivo, dimensões, SHA-256 dos bytes e hash dos pixels RGB decodificados. Validar classe inteira existente e caixas YOLO normalizadas: centro, largura e altura finitos, dimensões positivas e limites coerentes com a imagem. Preservar imagens sem objetos quando legítimas; não inventar rótulos ausentes. Registrar arquivos corrompidos e exclusões em vez de descartá-los silenciosamente.

Antes de treinar, verificar duplicatas exatas entre splits tanto nos bytes quanto nos pixels. Se houver coincidência, preservar a partição de teste e excluir as cópias de treino/validação da seleção efetiva, guardando o mapeamento e os originais; conflitos de rótulos exigem registro específico. Dentro de um split, duplicatas não devem inflar contagens. Se nomes ou hashes perceptuais sugerirem imagens quase idênticas, relatar e revisar a evidência antes de congelar a seleção, sem afirmar que ausência de igualdade exata elimina todos os vazamentos. A divisão pode não separar pessoas, locais, sessões ou cenas relacionadas; o teste é retido para este fine-tuning, sem prova de ineditismo em todo o pré-treinamento.

A conferência anterior ao treino encontrou zero duplicatas exatas de bytes/RGB e zero colisões no prefixo dos nomes. Uma triagem adicional usou dHash horizontal de 256 bits, após redução em cinza para 17×16, entre splits: distância de Hamming até 6 revelou dois pares; a única ampliação para até 16 revelou sete candidatos no total. Os sete foram vistos individualmente: três pares são quadros quase iguais; quatro compartilham cenário, com mudanças de pose/equipamento. A decisão conservadora foi retirar somente os sete membros de treino identificados, preservando teste, validação e todos os arquivos originais: **1.125 treino / 143 validação / 141 teste**. [Script da triagem](audit_data_similarity.py), [candidatos](resultados/audit_perceptual_candidates_d16.json), [decisões visuais](resultados/audit_perceptual_review.json). Não houve inferência ou treinamento antes da revisão; o protocolo inicial será preservado como não executado. A triagem não é revisão exaustiva de cenas nem garantia de independência entre as partições.

Durante o smoke, o carregador informou uma linha de anotação duplicada. O recálculo independente dos cinco campos por imagem, em precisão original e IEEE754 float32, confirmou somente `train/image187.txt`, linhas 1 e 6, classe `Person`. O [carregador oficial v8.3.221](https://raw.githubusercontent.com/ultralytics/ultralytics/v8.3.221/ultralytics/data/utils.py) converte rótulos para float32 e remove linhas iguais em memória. Assim, as **9.051 linhas de treino selecionadas representam 9.050 caixas únicas usadas pelo carregador**; validação tem 1.172 e teste 1.251, sem duplicatas ou colapsos adicionais por float32. [Conferência](resultados/audit_label_duplicates.json). Nenhum arquivo original foi alterado, e isso não muda o conjunto de teste nem o protocolo.

## Treinamento e retenção do teste

Usar `yolo12n.pt` de origem oficial e registrar seu hash. Carregar pesos `.pt` e ajustar a rede é diferente de instanciar `yolo12n.yaml` com pesos novos; a nota da aula preserva essa distinção. Registrar quais parâmetros são treináveis/congelados, a adaptação da cabeça às classes, otimizador, taxa, batch, resolução, épocas, seed e augmentations. Não chamar o procedimento de treino apenas da última camada sem evidência. [Documentação YOLO12](https://raw.githubusercontent.com/ultralytics/ultralytics/main/docs/en/models/yolo12.md).

O protocolo numérico será fixado antes da primeira época. Preservar argumentos resolvidos da biblioteca, versões de Python/PyTorch/CUDA/Ultralytics, comando/processo, saída por época, checkpoints best/last e hashes. Confirmar execução real na RTX 5080 pela disponibilidade/dispositivo CUDA, nome/capacidade, dispositivo dos tensores/parâmetros e evidência de uso durante treino; detectar a placa, isoladamente, não comprova treinamento nela. Não transferir o benchmark publicado de outra GPU para esta máquina.

O checkpoint é escolhido apenas pelo critério de fitness da validação da versão instalada, registrado com a época selecionada. O teste não escolhe época, hiperparâmetros, limiar ou exemplos favoráveis. Consultar labels do teste para integridade, contagem e seleção visual prévia é distinto de usar seu desempenho para ajustar o modelo. Se ocorrer problema de infraestrutura, preservar tentativa e motivo; uma eventual redução de batch por memória deve ser registrada como adaptação técnica, sem seleção posterior pelo teste.

Treino curto é piloto didático. O critério de conclusão é executar e registrar o fluxo com separação válida e métricas verificáveis; não há piso arbitrário de precisão nem obrigação de melhorar até parecer bom. Resultados fracos, falsos positivos, omissões e classes sem acerto devem permanecer visíveis.

## Métricas com definição explícita

Preservar todas as predições pós-NMS com confiança mínima **0,001**, caixa em pixels da imagem original, classe e score, inclusive imagens com zero predições. Registrar resolução, parâmetros de NMS, IoU de supressão, `max_det`, classe agnóstica ou não, e predição em batch/precisão. **IoU da NMS é distinto da IoU de associação com o rótulo.** Redimensionamento/letterbox não pode levar à comparação em escalas diferentes.

A avaliação independente principal usa confiança **0,25; 0,50; 0,75**, limite inclusivo, e **IoU≥0,50**. Para cada imagem e classe, ordenar previsões por confiança decrescente, com desempate determinístico pelo índice preservado; associar cada previsão ao rótulo ainda não usado de maior IoU que atinja o limiar. Cada previsão e cada rótulo participam de no máximo uma correspondência. Associação exige mesma classe. Uma classe errada produz FP da prevista e FN da correta; duplicata de uma detecção já associada é FP.

Com caixas XYXY, `IoU=interseção/união`, usando áreas contínuas em pixels, sem adicionar 1 às larguras/alturas. TP são pares aceitos; FP são previsões restantes; FN são rótulos restantes. Registrar pares e motivos permite examinar os resultados. A confiança não é tratada como probabilidade calibrada de acerto.

A exportação de baixa confiança pode conter caixas previstas de área zero depois de recortadas aos limites da imagem. Elas permanecem no raw: coordenadas finitas e não invertidas são aceitas nas previsões, IoU é zero e, se passarem o limiar de confiança, serão FP. Isso não permite rótulos GT degenerados. A quantidade e a confiança máxima dessas previsões serão relatadas, incluindo quantas passam os três limiares fixos; não se deve descartá-las silenciosamente para melhorar métricas.

Por classe e em agregação micro:

`P=TP/(TP+FP)`; `R=TP/(TP+FN)`; `F1=2TP/(2TP+FP+FN)`.

Quando não houver denominador, registrar `null`/não definido e os contadores, não inventar precisão perfeita. F1 é zero quando há erros e nenhum TP; uma classe sem rótulos nem predições tem F1 não definido. Registrar suporte de GT por classe. Agregação macro, se mostrada, deve declarar quais classes entram na média; a micro soma primeiro TP/FP/FN.

AP50 e AP50:95, inclusive por classe, serão preservados como **métricas nativas Ultralytics** com versão, exportação JSON/matriz AP e configuração de avaliação. Conferir consistência da média com o vetor por classe e as IoUs declaradas; não afirmar que foram recalculadas pelo matching independente acima. A implementação nativa pode usar associação e interpolação distintas. O [código de referência COCO](https://raw.githubusercontent.com/cocodataset/cocoapi/master/PythonAPI/pycocotools/cocoeval.py) ajuda a explicitar o papel de IoU, limite de detecções, ordenação e recall; relatar simplesmente “COCO mAP” exige compatibilidade efetiva, não só dez limiares de IoU.

Precisão/recall automáticos da biblioteca podem corresponder ao limiar que maximiza F1 em sua curva; não são necessariamente os resultados em confiança 0,25, 0,50 ou 0,75. Separar essas tabelas e identificar seus limiares. Não usar “accuracy” genérica: o conjunto de verdadeiros negativos em detecção de caixas não é definido da mesma forma que numa classificação binária simples.

## ROS, figuras e interpretação

Se executado, o replay ROS é uma etapa separada: as primeiras 12 imagens do teste ordenadas por `(SHA-256 dos bytes, caminho)`, selecionadas antes da inferência, publicadas como mensagens de imagem e processadas pelo detector. Registrar IDs/stamps, hash dos pixels, modelo usado e mensagens recebidas com caixas/classes/confiança. Reproduzir imagens conhecidas em um tópico demonstra integração e transporte; não é câmera ao vivo, novo teste estatístico ou atuação robótica. O resultado em pixels não constitui posição 3D ou distância métrica ao robô.

Figuras devem incluir erros e ausência de detecção quando ocorrerem na amostra pré-selecionada, não apenas acertos. Curvas por limiar no teste descrevem resultados já congelados; não servem para escolher retroativamente o limiar de implantação. Tempo de inferência deve informar o que foi medido (rede, pré/pós-processamento ou caminho completo), warmup, sincronização CUDA e número de amostras. Não há benchmark amplo entre modelos nesta rodada.

## Auditoria e limites

A auditoria será dirigida a cinco pontos: identidade/separação dos dados; treino/checkpoint e GPU reais; integridade das predições e coordenadas; matching/TP/FP/FN/P/R/F1 independente; coerência das métricas nativas e eventual replay. A fonte de cálculo será o raw/manifesto, não apenas um resumo do executor. O parecer conterá script reproduzível, contagens derivadas, hashes, `all_passed`, `check_count` e limitações. Não são necessários centenas de testes que apenas reproduzam o código.

Esta prática não valida segurança industrial, identificação facial, robustez universal, generalização para outras obras ou desempenho em vídeo contínuo. Ruído de anotação, classes raras, correlação de cenas, pré-treinamento e pequeno orçamento de treino limitam as conclusões. O resultado é evidência didática local de detecção, adaptação e avaliação, sem afirmar uma nova contribuição científica por si só.
