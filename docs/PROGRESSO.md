# Progresso de execução - trabalho final SRI

Data de organização: 07/11/2026. Escopo: conferir atividades 1–5, executar Nav2 e criar projeto GitHub profissional. Execução em cópia isolada; fontes originais preservadas.

## Decisões

- Ruling: reutilizar as práticas Gazebo/Webots com a identificação explícita do ambiente; não converter resultados históricos entre simuladores.
- Ruling: criar o GitHub pessoal como privado; acesso do professor e envio ao AVA serão registrados separadamente.
- Ruling: não enviar treino/validação completos, ambientes Python ou instaladores ao Git; incluir teste, pesos, fontes e download do dataset com hash.
- Ruling: manter tentativas falhas e distinguir nova simulação de recálculo de auditoria.
- Ruling: instrumentar o TurtleBot3 oficial com PosePublisher apenas para medir a pose de referência; não alterar dinâmica nem usar essa pose no controle.

## Etapas

- [x] Inventário e cópia das práticas, com proveniência.
- [x] Oito auditorias históricas recalculadas e aprovadas; primeira falha de integração por logs ausentes preservada e corrigida.
- [x] Nova execução Turtlesim: quatro cenários aprovados, quadrado e alvo abaixo de 0,05 unidade.
- [x] Nova inferência YOLO/ROS/CUDA: 12 imagens, 78 caixas, mensagem inválida rejeitada, 12 verificações aprovadas.
- [x] Contrato do sequenciamento: quatro testes observados falhando antes da implementação e passando depois.
- [x] Compilação do pacote ROS 2 e missão Nav2 com quatro destinos concluídos.
- [x] Pose independente do Gazebo registrada; 16 verificações de aceitação aprovadas na seleção inicial.
- [x] Seis READMEs, README principal, matriz de requisitos, guia de defesa, gráfico PNG/SVG e CI preparados.
- [x] Revisão independente e ajustes: watchdog, dependência Webots e saída LiDAR em pasta nova; sete testes aprovados.
- [x] Publicação privada em https://github.com/andreiamaral/pucpr-sri-trabalho-final, branch main; estado remoto conferido.
- [x] CI configurada e conferida: job hospedado impedido de iniciar por restrição da conta; comandos equivalentes aprovados localmente. Não declarar CI remota verde.
- [x] Sincronização do registro focado no trabalho final nas duas cópias Obsidian, com hashes iguais e backups dos índices alterados.

## Verificação final

A missão selecionada após o watchdog é `evidencias/nav2/20261107T231035Z`: quatro resultados SUCCEEDED, odometria/TF e referência independente do Gazebo. Além da reprodução nominal em clone limpo, a versão baixada do GitHub é conferida pelos mesmos comandos de estrutura, testes e hashes; o log fica em `evidencias/reproducao_clone/github_checkout_checks.log`.

## Limitações e dados pendentes

As execuções são em simulação ou em imagens; não houve hardware robótico. O novo mapa Nav2 é conhecido e gerado da geometria, sem SLAM. Dados da primeira missão sem PosePublisher não foram usados como prova de erro físico simulado. A data de entrega/defesa prática e o usuário GitHub do professor não foram fornecidos. Não houve envio ao AVA nem defesa.
