# Atividade 06 — Nav2 com quatro destinos sequenciais

## Objetivo

Executar TurtleBot3 e Nav2 em simulação, localizar o robô, enviar quatro destinos, monitorar a posição e só iniciar a próxima meta depois da chegada confirmada.

## Desenvolvimento

O cenário local usa **Gazebo Harmonic e TurtleBot3 Burger oficial**. Um mapa de ocupação é gerado da mesma geometria das paredes/caixas; **AMCL** estima `map → odom`, o DiffDrive publica `odom → base_footprint` e o estado do robô completa os frames dos sensores. O Nav2 planeja e controla o movimento; o pacote desta atividade gerencia a missão.

```mermaid
flowchart LR
  G[Quatro metas em map] --> M[Gerenciador da missão]
  M --> A[NavigateToPose: uma meta ativa]
  A --> N[Nav2: planejamento e controle]
  N --> R[TurtleBot3 no Gazebo]
  R --> O[Odometria e LiDAR]
  O --> T[TF2: odom para map no timestamp]
  T --> C{Ação SUCCEEDED e distância ≤ 0,22 m?}
  C -->|sim| M
  C -->|não| F[Interromper e registrar]
```

As metas são `(1,5; -1,5)`, `(1,5; 1,5)`, `(-1,5; 1,5)` e `(-1,5; -1,5)` m no frame `map`, com orientações configuradas. Esses valores, tolerâncias e cenário são escolhas desta implementação. O envio aguarda o lifecycle **active** do `bt_navigator`. Uma resposta de ação bem-sucedida só permite a próxima meta se a odometria transformada estiver recente e dentro da tolerância. Rejeição, aborto e timeout encerram a missão.

A pose verdadeira do Gazebo é coletada por um **PosePublisher usado somente para avaliação**. Não alimenta o controle, a localização ou a escolha das metas. A instrumentação não modifica massas, colisões, juntas ou parâmetros do DiffDrive do modelo oficial.

## Código-fonte

- [mission_core.py](nav2_ws/src/sri_nav2_mission/sri_nav2_mission/mission_core.py): valida quatro metas e impede concorrência/avanço sem chegada.
- [mission_node.py](nav2_ws/src/sri_nav2_mission/sri_nav2_mission/mission_node.py): ação, odometria/TF2, lifecycle, eventos, timeout e CSV.
- [mission.yaml](config/mission.yaml): alvos e limites.
- [prepare_simulation.py](scripts/prepare_simulation.py): mundo, mapa e parâmetros do ambiente.
- [run_simulation.py](scripts/run_simulation.py): inicia e encerra os processos da própria execução.
- [verify_run.py](scripts/verify_run.py): verificação independente da ordem e das chegadas registradas.

## Instruções de execução

```bash
bash scripts/install_ros_dependencies.sh
bash atividades/06_nav2/run.sh
# Com janela gráfica:
bash atividades/06_nav2/run.sh --gui
```

O `run.sh` compila com `colcon`, carrega o overlay e executa a missão. Para executar só o gerenciador com a pilha já ativa, carregue `source atividades/06_nav2/nav2_ws/install/setup.bash` e use `ros2 run sri_nav2_mission mission --config <mission.yaml> --out <pasta_nova>`, no mesmo `ROS_DOMAIN_ID` da pilha. O executor completo usa domínio 216 e partição Gazebo própria.

## Resultados e evidências

[Relatório da execução selecionada](../../evidencias/nav2/RELATORIO.md) · [gráfico](../../evidencias/nav2/trajetoria.png) · [seleção e auditoria](../../evidencias/nav2/selecionado.json).

Cada tentativa preserva `events.jsonl`, `mission_result.json`, `odometry.csv`, `truth.csv`, os logs do Gazebo/Nav2 e o registro de encerramento. As primeiras tentativas registram um erro de caminho do mapa e uma rejeição antes da ativação do lifecycle; foram corrigidos na geração da configuração e na condição de início. A execução sem o observador independente também foi preservada, sem atribuir a ela medidas de pose verdadeira.

## Discussão

Odometria e posição real simulada são medidas distintas; o relatório mostra ambas quando disponíveis. O mapa é conhecido e gerado analiticamente, não por SLAM. Uma missão bem-sucedida em cenário determinístico não garante navegação em qualquer ambiente ou hardware. Avisos transitórios de TF/LiDAR e as tentativas malsucedidas permanecem nos logs para análise da defesa.
