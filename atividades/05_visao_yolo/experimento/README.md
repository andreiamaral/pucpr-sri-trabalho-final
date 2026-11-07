# Detecção de objetos com YOLO12 — prática A06-1

Executado em 18/10/2026 por solicitação de Andrei Dal Canton do Amaral. **Fine-tuning de YOLO12n na NVIDIA GeForce RTX 5080 Laptop GPU, teste em 141 imagens retidas e inferência por tópicos ROS 2 concluídos.** Em confiança ≥0,25 e IoU de associação ≥0,50, foram 863 acertos, 316 falsas detecções e 388 omissões frente aos 1.251 rótulos do teste. Precisão 73,20%, recall 68,98%, F1 71,03%.

## Relação com a aula

SRI6 pp.18–19 propõe a prática e aponta YOLO12; p.20 trabalha métricas. As notas das aulas 6-1/6-2 registram detecção de caixas/classes, treinamento e integração ROS. A demonstração usa **Chave/Tomada**, mas seu dataset não foi localizado nos materiais disponíveis. Aqui foi executada uma **adaptação com Construction-PPE**, base pública de 11 classes de pessoas/equipamentos de proteção. A aula não confirmou tarefa formal, prazo ou meta de desempenho. Dataset, 20 épocas e testes são escolhas desta execução.

Não foram reproduzidos coleta com webcam, anotação manual nem o treinamento exato de Chave/Tomada. O teste ROS usa replay de imagens estáticas; não houve câmera ao vivo, movimento de robô, RViz aberto, tracking, segmentação ou identificação de pessoas. As caixas estão em pixels, sem distância ou posição 3D.

## Dados, separação e treinamento

| Divisão efetiva | Imagens | Caixas anotadas |
|---|---:|---:|
| Treino | 1125 | 9051 |
| Validação | 143 | 1172 |
| Teste | 141 | 1251 |

Os 1.416 arquivos originais, dimensões, rótulos e hashes de bytes/pixels foram conferidos. Não havia imagens exatamente duplicadas, rótulos inválidos nem caixas fora da imagem. Havia uma linha de anotação repetida em `train/image187.txt` (classe `Person`, linhas 1 e 6): o carregador removeu a repetição em memória, resultando em **9.050 caixas efetivamente carregadas no treino**, frente às 9.051 linhas preservadas na tabela. Validação e teste não têm essa duplicação. A conferência dos três splits está em `resultados/audit_label_duplicates.json`.

**A triagem perceptual e visual retirou sete imagens de treino**: três quadros quase duplicados e quatro imagens com cenário relacionado ao teste. A busca usou dHash de 256 bits, distância ≤16, seguida de inspeção visual dos sete candidatos. Originais, candidatos e decisões foram preservados em `resultados/audit_perceptual_review.json`; validação e teste foram mantidos. O manifesto e protocolo iniciais também foram preservados antes de congelar a versão revisada, sem resultados de treino/teste envolvidos nessa decisão. Essa triagem não elimina toda correlação entre cenas, pessoas ou locais e não comprova ineditismo em todo o pré-treinamento.

Pesos iniciais oficiais `yolo12n.pt`, pré-treinados em COCO. Ajuste da rede para 11 classes: 2,570,177 parâmetros treináveis de 2,570,193 totais, conforme estrutura preservada. Não se tratou de treinar somente a última camada. Treino principal: **20 épocas, 416×416, batch 8, seed 20261018, SGD, lr inicial 0,01, float32/AMP desativado**. Argumentos completos, augmentations e parâmetros congelados estão nos arquivos de execução.

O teste inicial de uma época usou apenas treino/validação; seus pesos foram descartados para seleção. O treino principal reiniciou dos pesos oficiais. `best.pt` foi escolhido pela validação: maior fitness registrada na época **20**. O teste não escolheu checkpoint, limiares ou hiperparâmetros. Treino principal levou 3.85 min, incluindo validações e finalização; não é um benchmark de GPU. PyTorch 2.9.1+cu128, CUDA 12.8, Ultralytics 8.3.221; uso CUDA comprovado por parâmetros/tensores e registros do treino.

## Avaliação retida

As previsões pós-NMS foram exportadas a partir de confiança 0,001, com IoU de NMS 0,70 e limite 300. As contagens abaixo associam previsões e rótulos da **mesma classe**, por confiança decrescente e maior IoU disponível ≥0,50, sem reutilizar caixas. Esses limiares foram fixados antes do teste. IoU de NMS e IoU de associação têm funções distintas.

O arquivo bruto contém 436 previsões de área zero, com confiança máxima de 0,00944. Elas foram preservadas; o leitor de métricas foi corrigido para aceitar essas previsões com IoU zero, mantendo a exigência de área positiva para os rótulos. Nenhuma alcança 0,25, 0,50 ou 0,75; portanto não altera as contagens desses limiares. A correção ocorreu após a primeira leitura do teste, sem mudar predições, pesos ou critérios. Ver `resultados/degenerate_predictions.json` e o registro de execução.

| Confiança mínima | TP | FP | FN | Precisão | Recall | F1 |
|---|---:|---:|---:|---:|---:|---:|
| 0.25 | 863 | 316 | 388 | 73,20% | 68,98% | 71,03% |
| 0.50 | 760 | 97 | 491 | 88,68% | 60,75% | 72,11% |
| 0.75 | 502 | 21 | 749 | 95,98% | 40,13% | 56,60% |

Métricas **nativas Ultralytics** no teste: **mAP50 53,64%** e **mAP50:95 26,54%**. São métricas agregadas por classe em diferentes limiares; não equivalem a uma “porcentagem de fotos corretas”. Foram mantidas separadas das contagens acima, cuja associação e cálculo foram reproduzidos independentemente. A revisão passou em 42 verificações, registradas em `AUDITORIA_INDEPENDENTE.md` e `.json`; o AP nativo foi conferido quanto à consistência, sem recalculá-lo por outra implementação. Precisão/recall nativos podem usar um ponto de operação escolhido na curva F1, diferente de 0,25.

![Acertos, erros e limiares](visuais/metricas_teste.png)

| Classe original | Rótulos | TP | FP | FN | Precisão | Recall | F1 |
|---|---:|---:|---:|---:|---:|---:|---:|
| helmet | 192 | 173 | 25 | 19 | 87,37% | 90,10% | 88,72% |
| gloves | 163 | 114 | 20 | 49 | 85,07% | 69,94% | 76,77% |
| vest | 178 | 153 | 43 | 25 | 78,06% | 85,96% | 81,82% |
| boots | 211 | 140 | 88 | 71 | 61,40% | 66,35% | 63,78% |
| goggles | 52 | 37 | 8 | 15 | 82,22% | 71,15% | 76,29% |
| none | 65 | 35 | 32 | 30 | 52,24% | 53,85% | 53,03% |
| Person | 236 | 193 | 47 | 43 | 80,42% | 81,78% | 81,09% |
| no_helmet | 40 | 8 | 20 | 32 | 28,57% | 20,00% | 23,53% |
| no_goggle | 33 | 2 | 1 | 31 | 66,67% | 6,06% | 11,11% |
| no_gloves | 58 | 8 | 32 | 50 | 20,00% | 13,79% | 16,33% |
| no_boots | 23 | 0 | 0 | 23 | não definido | 0,00% | 0,00% |

![Treino e validação](visuais/curvas_treino.png)

## Conferência visual

A amostra foi fixada **antes do treino**, pelas primeiras 12 imagens de teste ordenadas por SHA-256; as primeiras seis aparecem abaixo. Não foi selecionada pelos melhores resultados. Verde: previsão associada (TP). Rosa: previsão sem associação (FP). Laranja tracejado: rótulo sem previsão aceita (FN). Ruído de anotação pode afetar esses rótulos de acerto/erro.

![Amostra fixa, com detecções e omissões](visuais/amostra_teste.png)

## Integração ROS 2 Jazzy

Três processos locais separados publicaram imagens, executaram inferência GPU e observaram mensagens em `/mestrado_objetos/image_raw`, `/mestrado_objetos/detections`, `/mestrado_objetos/annotated` e `/mestrado_objetos/status`. As **12 imagens válidas** produziram **78 caixas**, recebidas como `vision_msgs/Detection2DArray`; também chegaram as 12 imagens anotadas. Stamps, dimensões, classes, scores, caixas e hashes dos pixels foram verificados.

Uma 13ª mensagem, cópia de imagem com codificação deliberadamente inválida, foi rejeitada com status de erro e sem publicar detecções ou anotação. Todas as 12 verificações de transporte/saída passaram. Processos próprios encerrados. Campo de pose 3D da mensagem não foi estimado; IDs de detecção são locais à mensagem e não identificam pessoas nem mantêm trajetórias.

Após warmup, `predict` sincronizado com CUDA levou em média 11.04 ms (mín. 8.74; máx. 13.30) nas 12 imagens. Inclui pré/pós-processamento; não inclui todo o transporte ROS e não mede FPS de vídeo contínuo.

## Limites e interpretação

- Treino curto e didático, sem comparação controlada entre arquiteturas ou seeds; não demonstra robustez geral nem representa contribuição científica validada.
- Classes são desbalanceadas. `no_boots`, por exemplo, tem apenas 4 caixas na validação e 23 no teste. Em confiança ≥0,25, não houve detecções dessa classe: 0 TP, 0 FP e 23 FN; precisão indefinida, recall e F1 iguais a zero. Sua estimativa é particularmente frágil, e o modelo não atendeu a essa classe neste teste.
- FP/FN são relativos às anotações existentes. Falhas, classes sem acerto e cenas difíceis permanecem nos dados e figuras. A confiança não foi calibrada como probabilidade de acerto.
- Classes `none`, `Person` e `no_*` foram preservadas como fornecidas. Não usar as previsões deste piloto para decidir conformidade ou segurança de trabalhadores.

## Arquivos e repetição local

`README_EXECUCAO.md` registra ambiente, comandos, tentativas e eventuais reparos. `METODO_E_CRITERIOS.md` registra critérios anteriores aos resultados. `resultados/predeclared_protocol.json` fixa os parâmetros; manifestos registram cada imagem/rótulo; `attempts/` preserva smoke, treino, avaliação, logs e saídas brutas. `resultados/contagens/` contém contagens e associações. `models/fine_tuned_best.pt` é o checkpoint final (SHA-256 `68770796523e4048db953e429b666ceada66f6363c4293d56a0f82cf8ca58456`). `ros/selected_run.json` aponta a execução ROS; `visuais/proveniencia_figuras.json` liga figuras às fontes.

Ambiente separado no WSL: `/home/andre/puc_simulators/a06_yolo_runtime_20261018/venv`. Não foi incorporado ao pacote de evidências. Os arquivos de seleção YAML/listas preservam caminhos locais da execução; ao repetir em outro diretório, regenerar esses caminhos sem alterar a separação dos dados. O ZIP original baixado permanece no workspace; imagens/rótulos extraídos, URL e hash estão no pacote, sem duplicar o ZIP de origem.

**Estado das aulas: 10 das 11 práticas executadas tecnicamente, contando A06-1 como adaptação documentada. A07-1/Nav2 permanece pendente.** A reprodução exata de Chave/Tomada continua indisponível; a proposta MATLAB de SRI5 p.18 não foi reproduzida e está fora dessa contagem. Entrega e aprovação acadêmica não comprovadas.

## Fontes

- [Ultralytics — YOLO12](https://docs.ultralytics.com/pt/models/yolo12/): modelo e uso de pesos pré-treinados.
- [Construction-PPE](https://docs.ultralytics.com/datasets/detect/construction-ppe/): dataset, divisão e atribuição. Autores: Mrunmayee Dalvi, Niyati Singh, Sahil Bhingarde e Ketaki Chalke (2025); licença AGPL-3.0 explicitamente informada pela fonte.
- `fontes/SRI6-pagina-018.png` a `020.png` e notas consultadas das aulas 6-1/6-2: vínculo com o conteúdo disponível. Esta rodada não equivale a uma nova revisão integral dos vídeos.
