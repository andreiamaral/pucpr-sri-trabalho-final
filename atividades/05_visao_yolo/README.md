# Atividade 05 — detecção de objetos com YOLO12

## Objetivo

Implementar detecção de objetos, demonstrar os resultados em imagens e discutir métricas e erros.

## Desenvolvimento

YOLO12n pré-treinado em COCO recebeu fine-tuning de 20 épocas no conjunto público **Construction-PPE**, com 11 classes. É uma adaptação da demonstração Chave/Tomada dos materiais. Treino, validação e teste são separados; o checkpoint é selecionado pela validação. A avaliação retida usa 141 imagens. O replay ROS publica imagens, executa inferência em outro processo e verifica a entrega de caixas/classes e imagens anotadas.

## Código-fonte

- [run_detection.py](experimento/scripts/run_detection.py): treino, validação e avaliação.
- [replay_nodes.py](experimento/ros/replay_nodes.py): publicador, detector e observador ROS.
- [run_replay.py](experimento/ros/run_replay.py): execução isolada e verificação das mensagens.
- [audit_detection.py](experimento/audit_detection.py): recálculo de métricas e consistência dos artefatos.
- [preparar_dados.py](preparar_dados.py): download opcional do conjunto completo e YAML portátil.

## Instruções de execução

Criar um ambiente Python 3.12 compatível com ROS (`--system-site-packages`) e instalar a versão usada de Ultralytics. A execução CUDA depende de PyTorch compatível com a GPU; o ambiente original registrou torch 2.9.1+cu128 e Ultralytics 8.3.221. O arquivo de ambiente preservado contém os detalhes. Para replay na GPU:

```bash
source /opt/ros/jazzy/setup.bash
export SRI_VISION_PYTHON=/caminho/para/venv/bin/python
bash atividades/05_visao_yolo/run_replay.sh
```

Os pesos ajustados e as imagens de teste necessárias estão no projeto. Para reconstruir o conjunto de treino/validação excluído do Git, execute `python3 atividades/05_visao_yolo/preparar_dados.py --download`. Antes de um novo treino, esse comando também resolve os caminhos do YAML para a cópia atual. As instruções detalhadas do experimento e os hiperparâmetros estão em [README_EXECUCAO](experimento/README_EXECUCAO.md).

## Resultados e evidências

Na avaliação histórica, confiança ≥0,25 e IoU de associação ≥0,50 produziram **863 TP, 316 FP e 388 FN**: precisão **73,20%**, recall **68,98%** e F1 **71,03%**. São métricas de detecções, não porcentagem de imagens inteiramente corretas.

Nova inferência ROS em **07/11/2026** na **RTX 5080 Laptop GPU**: 12 imagens, **78 caixas**, uma mensagem com codificação inválida rejeitada e **12 verificações aprovadas**. As entradas são as mesmas imagens determinísticas selecionadas antes do treino. Consulte [nova execução](experimento/ros/attempts/20261107T225329Z/verification.json), as imagens `annotated_01.jpg` a `annotated_12.jpg` e [relatório histórico](experimento/README.md).

### Curvas e matriz de confusão do teste retido

Gráficos gerados pela avaliação nativa da Ultralytics nas 141 imagens de teste (pasta [native_test](experimento/attempts/20261019T005228Z_evaluate/native_test/)). Nessas curvas, a linha azul grossa é a média entre as 11 classes, enquanto os 73,20%/68,98%/71,03% acima somam todas as detecções num limiar fixo; por isso os valores não coincidem.

![Curva F1 × confiança](experimento/attempts/20261019T005228Z_evaluate/native_test/BoxF1_curve.png)

**F1 × confiança:** o F1 é a média harmônica de precisão e recall para cada limiar de confiança. O pico da média entre classes é 0,53, em confiança 0,218, próximo do limiar 0,25 usado nas contagens.

![Curva de precisão × confiança](experimento/attempts/20261019T005228Z_evaluate/native_test/BoxP_curve.png)

**Precisão × confiança:** ao exigir mais confiança, sobram menos detecções falsas e a precisão tende a subir.

![Curva de recall × confiança](experimento/attempts/20261019T005228Z_evaluate/native_test/BoxR_curve.png)

**Recall × confiança:** o efeito é o oposto: com limiar mais alto o modelo deixa de encontrar mais objetos rotulados, e o recall cai.

![Curva precisão × recall](experimento/attempts/20261019T005228Z_evaluate/native_test/BoxPR_curve.png)

**Precisão × recall:** a área sob cada curva é o AP da classe, com IoU 0,5. A média é o mAP50 de 0,536; as classes de presença (capacete 0,920, colete 0,887) vão bem, e as de ausência (`no_gloves` 0,093, `no_boots` 0,088) quase não são detectadas.

![Matriz de confusão](experimento/attempts/20261019T005228Z_evaluate/native_test/confusion_matrix.png)

**Matriz de confusão:** cruza a classe prevista com a classe verdadeira e inclui uma linha e uma coluna de fundo (`background`), que correspondem a objetos perdidos e a falsas detecções. A [versão normalizada](experimento/attempts/20261019T005228Z_evaluate/native_test/confusion_matrix_normalized.png) mostra as mesmas informações em proporções.

## Discussão

Precisão e recall respondem a perguntas diferentes; mudar o limiar altera o compromisso entre falsas detecções e omissões. O replay usa imagens estáticas, sem câmera ao vivo, estimativa de distância, identificação de pessoas ou controle de um robô. A licença e as condições do dataset e do modelo devem ser respeitadas; consulte o NOTICE.
