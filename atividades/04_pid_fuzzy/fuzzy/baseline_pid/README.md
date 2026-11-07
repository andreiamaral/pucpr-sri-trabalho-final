# Baseline PID preservado para comparação

Esta pasta contém cópias exatas de doze registros selecionados de cada uma das três chegadas PID aprovadas em A05-1, sem alterar a prática original. O [manifesto de origem](source_manifest.json) registra os caminhos originais e SHA-256 das 42 cópias. A [seleção local](resultados/selected_runs.json) aponta somente para reta, diagonal e alvo atrás; os ensaios de perda e timeout PID permanecem no pacote original.

Os relatórios originais completos ficam em `registro_original/`. Os arquivos Markdown foram preservados byte a byte com extensão `.md.txt`: seus links representam o contexto histórico do pacote PID completo, não a seleção reduzida desta pasta. O JSON de auditoria original cobre cinco casos e 160 verificações; a comparação atual recalcula os três casos a partir dos dados nativos copiados.

Cada caso tem `scenario.json`, `scenario.wbt`, `geometry.json`, `odometry_config.json`, `odom_origin.json`, `encoders_native.jsonl`, `truth_native.jsonl`, `pid_steps.jsonl`, `commands.jsonl`, `events.jsonl`, `controller_summary.json` e `execution.json`. Esses registros permitem conferir parâmetros, ambiente, origem, trajetória, erros e tempos sem executar novamente o PID. A comparação é descritiva de uma execução por cenário e controlador.
