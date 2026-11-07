"""Write the readable report from measured results, never from planned outcomes."""
from pathlib import Path
import json
ROOT=Path(__file__).resolve().parent
TITLE='Prática - Detecção de objetos com YOLO12 - 2026-10-18'
ASSETS='Obsidian/Andrei Amaral/07 Assets/Mestrado PUC/SRI/Detecção de objetos YOLO12 2026-10-18'
def load(p):return json.loads(p.read_text(encoding='utf-8'))
def pct(x):return 'não definido' if x is None else f'{100*x:.2f}%'.replace('.',',')
def main():
    train=load(ROOT/'resultados/training_selection.json');evaluation=load(ROOT/'resultados/evaluation_selection.json')
    audit=load(ROOT/'AUDITORIA_INDEPENDENTE.json')
    if not audit['all_passed']:raise ValueError('Independent audit did not pass')
    execution=load(ROOT/train['attempt']/'execution.json');structure=load(ROOT/train['attempt']/'model_training_structure.json')
    cfg=load(ROOT/'resultados/predeclared_protocol.json');manifest=load(ROOT/'resultados/dataset_manifest_selected.json')
    split_counts={s:{'images':sum(r['split']==s for r in manifest['images']),'boxes':sum(len(r['labels']) for r in manifest['images'] if r['split']==s)} for s in ['train','val','test']}
    metrics=load(ROOT/'resultados/contagens/metrics.json');native=load(ROOT/evaluation['native_metrics_path'])['results_dict']
    ros_selected=load(ROOT/'ros/selected_run.json');ros=load(ROOT/ros_selected['path']/'verification.json')
    if execution['status']!='complete' or train['completed_epochs']!=20 or not ros['all_passed'] or not ros_selected['all_process_groups_absent']:raise ValueError('Experiments not complete')
    rows=load(ROOT/train['attempt']/'epoch_timings.json');epochs=[r for r in rows if r['event']=='training_epoch'];best=max(epochs,key=lambda r:(r['fitness'],r['epoch']))
    primary=next(x for x in metrics['thresholds'] if x['confidence_threshold']==.25);m=primary['micro']
    table='| Confiança mínima | TP | FP | FN | Precisão | Recall | F1 |\n|---|---:|---:|---:|---:|---:|---:|\n'
    for r in metrics['thresholds']:
        c=r['micro'];table+=f"| {r['confidence_threshold']:.2f} | {c['tp']} | {c['fp']} | {c['fn']} | {pct(c['precision'])} | {pct(c['recall'])} | {pct(c['f1'])} |\n"
    class_table='| Classe original | Rótulos | TP | FP | FN | Precisão | Recall | F1 |\n|---|---:|---:|---:|---:|---:|---:|---:|\n'
    for c in primary['per_class']:
        class_table+=f"| {c['class_name']} | {c['gt_count']} | {c['tp']} | {c['fp']} | {c['fn']} | {pct(c['precision'])} | {pct(c['recall'])} | {pct(c['f1'])} |\n"
    body=f'''# Detecção de objetos com YOLO12 — prática A06-1

Executado em 18/10/2026 por solicitação de Andrei Dal Canton do Amaral. **Fine-tuning de YOLO12n na {execution['gpu']}, teste em 141 imagens retidas e inferência por tópicos ROS 2 concluídos.** Em confiança ≥0,25 e IoU de associação ≥0,50, foram {m['tp']} acertos, {m['fp']} falsas detecções e {m['fn']} omissões frente aos 1.251 rótulos do teste. Precisão {pct(m['precision'])}, recall {pct(m['recall'])}, F1 {pct(m['f1'])}.

## Relação com a aula

SRI6 pp.18–19 propõe a prática e aponta YOLO12; p.20 trabalha métricas. As notas das aulas 6-1/6-2 registram detecção de caixas/classes, treinamento e integração ROS. A demonstração usa **Chave/Tomada**, mas seu dataset não foi localizado nos materiais disponíveis. Aqui foi executada uma **adaptação com Construction-PPE**, base pública de 11 classes de pessoas/equipamentos de proteção. A aula não confirmou tarefa formal, prazo ou meta de desempenho. Dataset, 20 épocas e testes são escolhas desta execução.

Não foram reproduzidos coleta com webcam, anotação manual nem o treinamento exato de Chave/Tomada. O teste ROS usa replay de imagens estáticas; não houve câmera ao vivo, movimento de robô, RViz aberto, tracking, segmentação ou identificação de pessoas. As caixas estão em pixels, sem distância ou posição 3D.

## Dados, separação e treinamento

| Divisão efetiva | Imagens | Caixas anotadas |
|---|---:|---:|
| Treino | {split_counts['train']['images']} | {split_counts['train']['boxes']} |
| Validação | {split_counts['val']['images']} | {split_counts['val']['boxes']} |
| Teste | {split_counts['test']['images']} | {split_counts['test']['boxes']} |

Os 1.416 arquivos originais, dimensões, rótulos e hashes de bytes/pixels foram conferidos. Não havia imagens exatamente duplicadas, rótulos inválidos nem caixas fora da imagem. Havia uma linha de anotação repetida em `train/image187.txt` (classe `Person`, linhas 1 e 6): o carregador removeu a repetição em memória, resultando em **9.050 caixas efetivamente carregadas no treino**, frente às 9.051 linhas preservadas na tabela. Validação e teste não têm essa duplicação. A conferência dos três splits está em `resultados/audit_label_duplicates.json`.

**A triagem perceptual e visual retirou sete imagens de treino**: três quadros quase duplicados e quatro imagens com cenário relacionado ao teste. A busca usou dHash de 256 bits, distância ≤16, seguida de inspeção visual dos sete candidatos. Originais, candidatos e decisões foram preservados em `resultados/audit_perceptual_review.json`; validação e teste foram mantidos. O manifesto e protocolo iniciais também foram preservados antes de congelar a versão revisada, sem resultados de treino/teste envolvidos nessa decisão. Essa triagem não elimina toda correlação entre cenas, pessoas ou locais e não comprova ineditismo em todo o pré-treinamento.

Pesos iniciais oficiais `yolo12n.pt`, pré-treinados em COCO. Ajuste da rede para 11 classes: {structure['parameters_trainable']:,} parâmetros treináveis de {structure['parameters_total']:,} totais, conforme estrutura preservada. Não se tratou de treinar somente a última camada. Treino principal: **20 épocas, 416×416, batch 8, seed 20261018, SGD, lr inicial 0,01, float32/AMP desativado**. Argumentos completos, augmentations e parâmetros congelados estão nos arquivos de execução.

O teste inicial de uma época usou apenas treino/validação; seus pesos foram descartados para seleção. O treino principal reiniciou dos pesos oficiais. `best.pt` foi escolhido pela validação: maior fitness registrada na época **{best['epoch']}**. O teste não escolheu checkpoint, limiares ou hiperparâmetros. Treino principal levou {execution['elapsed_s']/60:.2f} min, incluindo validações e finalização; não é um benchmark de GPU. PyTorch {execution['torch']}, CUDA {execution['cuda']}, Ultralytics {execution['ultralytics']}; uso CUDA comprovado por parâmetros/tensores e registros do treino.

## Avaliação retida

As previsões pós-NMS foram exportadas a partir de confiança 0,001, com IoU de NMS 0,70 e limite 300. As contagens abaixo associam previsões e rótulos da **mesma classe**, por confiança decrescente e maior IoU disponível ≥0,50, sem reutilizar caixas. Esses limiares foram fixados antes do teste. IoU de NMS e IoU de associação têm funções distintas.

O arquivo bruto contém 436 previsões de área zero, com confiança máxima de 0,00944. Elas foram preservadas; o leitor de métricas foi corrigido para aceitar essas previsões com IoU zero, mantendo a exigência de área positiva para os rótulos. Nenhuma alcança 0,25, 0,50 ou 0,75; portanto não altera as contagens desses limiares. A correção ocorreu após a primeira leitura do teste, sem mudar predições, pesos ou critérios. Ver `resultados/degenerate_predictions.json` e o registro de execução.

{table}
Métricas **nativas Ultralytics** no teste: **mAP50 {pct(native['metrics/mAP50(B)'])}** e **mAP50:95 {pct(native['metrics/mAP50-95(B)'])}**. São métricas agregadas por classe em diferentes limiares; não equivalem a uma “porcentagem de fotos corretas”. Foram mantidas separadas das contagens acima, cuja associação e cálculo foram reproduzidos independentemente. A revisão passou em {audit['check_count']} verificações, registradas em `AUDITORIA_INDEPENDENTE.md` e `.json`; o AP nativo foi conferido quanto à consistência, sem recalculá-lo por outra implementação. Precisão/recall nativos podem usar um ponto de operação escolhido na curva F1, diferente de 0,25.

![Acertos, erros e limiares](visuais/metricas_teste.png)

{class_table}
![Treino e validação](visuais/curvas_treino.png)

## Conferência visual

A amostra foi fixada **antes do treino**, pelas primeiras 12 imagens de teste ordenadas por SHA-256; as primeiras seis aparecem abaixo. Não foi selecionada pelos melhores resultados. Verde: previsão associada (TP). Rosa: previsão sem associação (FP). Laranja tracejado: rótulo sem previsão aceita (FN). Ruído de anotação pode afetar esses rótulos de acerto/erro.

![Amostra fixa, com detecções e omissões](visuais/amostra_teste.png)

## Integração ROS 2 Jazzy

Três processos locais separados publicaram imagens, executaram inferência GPU e observaram mensagens em `/mestrado_objetos/image_raw`, `/mestrado_objetos/detections`, `/mestrado_objetos/annotated` e `/mestrado_objetos/status`. As **12 imagens válidas** produziram **{ros['detection_count']} caixas**, recebidas como `vision_msgs/Detection2DArray`; também chegaram as 12 imagens anotadas. Stamps, dimensões, classes, scores, caixas e hashes dos pixels foram verificados.

Uma 13ª mensagem, cópia de imagem com codificação deliberadamente inválida, foi rejeitada com status de erro e sem publicar detecções ou anotação. Todas as {ros['check_count']} verificações de transporte/saída passaram. Processos próprios encerrados. Campo de pose 3D da mensagem não foi estimado; IDs de detecção são locais à mensagem e não identificam pessoas nem mantêm trajetórias.

Após warmup, `predict` sincronizado com CUDA levou em média {ros['predict_synchronized_wall_s']['mean']*1000:.2f} ms (mín. {ros['predict_synchronized_wall_s']['min']*1000:.2f}; máx. {ros['predict_synchronized_wall_s']['max']*1000:.2f}) nas 12 imagens. Inclui pré/pós-processamento; não inclui todo o transporte ROS e não mede FPS de vídeo contínuo.

## Limites e interpretação

- Treino curto e didático, sem comparação controlada entre arquiteturas ou seeds; não demonstra robustez geral nem representa contribuição científica validada.
- Classes são desbalanceadas. `no_boots`, por exemplo, tem apenas 4 caixas na validação e 23 no teste. Em confiança ≥0,25, não houve detecções dessa classe: 0 TP, 0 FP e 23 FN; precisão indefinida, recall e F1 iguais a zero. Sua estimativa é particularmente frágil, e o modelo não atendeu a essa classe neste teste.
- FP/FN são relativos às anotações existentes. Falhas, classes sem acerto e cenas difíceis permanecem nos dados e figuras. A confiança não foi calibrada como probabilidade de acerto.
- Classes `none`, `Person` e `no_*` foram preservadas como fornecidas. Não usar as previsões deste piloto para decidir conformidade ou segurança de trabalhadores.

## Arquivos e repetição local

`README_EXECUCAO.md` registra ambiente, comandos, tentativas e eventuais reparos. `METODO_E_CRITERIOS.md` registra critérios anteriores aos resultados. `resultados/predeclared_protocol.json` fixa os parâmetros; manifestos registram cada imagem/rótulo; `attempts/` preserva smoke, treino, avaliação, logs e saídas brutas. `resultados/contagens/` contém contagens e associações. `models/fine_tuned_best.pt` é o checkpoint final (SHA-256 `{train['best_sha256']}`). `ros/selected_run.json` aponta a execução ROS; `visuais/proveniencia_figuras.json` liga figuras às fontes.

Ambiente separado no WSL: `/home/andre/puc_simulators/a06_yolo_runtime_20261018/venv`. Não foi incorporado ao pacote de evidências. Os arquivos de seleção YAML/listas preservam caminhos locais da execução; ao repetir em outro diretório, regenerar esses caminhos sem alterar a separação dos dados. O ZIP original baixado permanece no workspace; imagens/rótulos extraídos, URL e hash estão no pacote, sem duplicar o ZIP de origem.

**Estado das aulas: 10 das 11 práticas executadas tecnicamente, contando A06-1 como adaptação documentada. A07-1/Nav2 permanece pendente.** A reprodução exata de Chave/Tomada continua indisponível; a proposta MATLAB de SRI5 p.18 não foi reproduzida e está fora dessa contagem. Entrega e aprovação acadêmica não comprovadas.

## Fontes

- [Ultralytics — YOLO12](https://docs.ultralytics.com/pt/models/yolo12/): modelo e uso de pesos pré-treinados.
- [Construction-PPE](https://docs.ultralytics.com/datasets/detect/construction-ppe/): dataset, divisão e atribuição. Autores: Mrunmayee Dalvi, Niyati Singh, Sahil Bhingarde e Ketaki Chalke (2025); licença AGPL-3.0 explicitamente informada pela fonte.
- `fontes/SRI6-pagina-018.png` a `020.png` e notas consultadas das aulas 6-1/6-2: vínculo com o conteúdo disponível. Esta rodada não equivale a uma nova revisão integral dos vídeos.
'''
    (ROOT/'README.md').write_text(body,encoding='utf-8')
    note=body
    for name in ['metricas_teste.png','curvas_treino.png','amostra_teste.png']:
        import re
        note=re.sub(r'!\[[^\]]*\]\(visuais/'+name+r'\)',f'![[{ASSETS}/{name}]]',note)
    note+='\n\n[[%s/Deteccao_Objetos_YOLO12_2026-10-18.zip|Pacote local de código, dados, modelos e evidências]]\n\nCópia expandida: `C:\\Users\\andre\\Desktop\\MestradoPUC\\deteccao_objetos_2026-10-18`.\n'%ASSETS
    front=f'---\ntitle: "{TITLE}"\ntype: "conhecimento"\nstatus: "executado tecnicamente; adaptação didática"\ncreated: "2026-10-18"\nupdated: "2026-10-18"\nprivacy: "privado"\ntags: [mestrado, pucpr, robotica, yolo, deteccao]\nproject: "[[Projeto - Mestrado PUC]]"\n---\n\n'
    (ROOT/'nota_obsidian.md').write_text(front+note,encoding='utf-8')
    print(json.dumps({'written':['README.md','nota_obsidian.md'],'primary':m,'native':native,'ros_detection_count':ros['detection_count']},ensure_ascii=False,indent=2))
if __name__=='__main__':main()
