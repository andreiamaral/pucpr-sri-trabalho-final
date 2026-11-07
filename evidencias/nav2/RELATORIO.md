# Nav2 - resultados da missão de quatro destinos

Execução selecionada: `20261107T231035Z` (UTC, 07/11/2026). **Quatro metas concluídas, uma de cada vez.** Verificação independente: **16/16 critérios aprovados**.

![Trajetória e erros de chegada](trajetoria.png)

| Destino | Alvo XY em map (m) | Resultado da ação | Erro pela localização (cm) | Erro pela pose do Gazebo (cm) | Duração de parede da meta (s) |
|---|---|---|---:|---:|---:|
| 1 | (1.5, -1.5) | SUCCEEDED (4) | 4.55 | 4.34 | 18.37 |
| 2 | (1.5, 1.5) | SUCCEEDED (4) | 12.12 | 8.35 | 14.57 |
| 3 | (-1.5, 1.5) | SUCCEEDED (4) | 11.86 | 13.62 | 14.46 |
| 4 | (-1.5, -1.5) | SUCCEEDED (4) | 4.01 | 9.33 | 16.76 |

## Como os resultados foram medidos

- ROS 2 Jazzy, Gazebo Harmonic e TurtleBot3 Burger oficial, com observador PosePublisher adicional somente para avaliação.
- Mapa de ocupação gerado das colisões conhecidas do mundo; localização AMCL. Não foi executado SLAM.
- `/odom` foi transformada para `map` no timestamp de aquisição antes da comparação com as metas.
- Uma meta seguinte só foi enviada depois do resultado SUCCEEDED e de posição recente dentro de **0,22 m**.
- A referência independente foi a pose do modelo no Gazebo, em eixos alinhados ao mapa. Ela não alimentou o controle.
- **1093 amostras de odometria** e **1324 amostras da pose do Gazebo**; percurso observado de aproximadamente **12.340 m** no intervalo registrado pelo observador.
- Os cinco grupos de processos criados pelo executor foram confirmados como encerrados.

## Evidências reproduzíveis

- [Eventos de envio, aceitação e resultado](20261107T231035Z/events.jsonl).
- [Resultado da missão](20261107T231035Z/mission_result.json), [auditoria independente](20261107T231035Z/verification.json) e [execução/encerramento](20261107T231035Z/execution.json).
- [Odometria e posição transformada](20261107T231035Z/odometry.csv) e [pose verdadeira simulada](20261107T231035Z/truth.csv).
- [Log Nav2](20261107T231035Z/nav2.log) e [log Gazebo](20261107T231035Z/gazebo.log).
- [Seleção e hashes](selecionado.json).

Verificar sem executar novamente: `python3 atividades/06_nav2/scripts/verify_run.py --check-only`, a partir da raiz do repositório. Para uma nova missão: `bash atividades/06_nav2/run.sh`.

## Tentativas e correções

1. `20261107T224908Z`: o map_server tentou abrir o `map.yaml` relativo do YAML do fabricante. A geração passou a resolver explicitamente o mapa local.
2. `20261107T225134Z`: meta rejeitada porque o servidor da ação já existia, mas o lifecycle ainda não estava ativo. Foi incluída consulta a `bt_navigator/get_state` antes do primeiro envio; a rejeição interrompeu a missão, conforme o contrato.
3. `20261107T225237Z`: quatro metas bem-sucedidas com posição por odometria/TF. Não havia pose independente registrada, portanto não foi selecionada para a comparação física simulada.
4. `20261107T225457Z`: quatro metas e pose independente do Gazebo disponíveis; primeira verificação completa de referência.
5. `20261107T231035Z`: nova missão após incluir o watchdog de idade da posição; quatro metas e referência independente confirmadas. Esta execução é a seleção atual.

Os avisos transitórios de TF e de fonte LiDAR permanecem nos logs. Estes ensaios determinísticos não estabelecem precisão em hardware, robustez universal, certificação de segurança ou superioridade estatística.
