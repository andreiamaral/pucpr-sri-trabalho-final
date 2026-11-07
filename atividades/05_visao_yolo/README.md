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

## Discussão

Precisão e recall respondem a perguntas diferentes; mudar o limiar altera o compromisso entre falsas detecções e omissões. O replay usa imagens estáticas, sem câmera ao vivo, estimativa de distância, identificação de pessoas ou controle de um robô. A licença e as condições do dataset e do modelo devem ser respeitadas; consulte o NOTICE.
