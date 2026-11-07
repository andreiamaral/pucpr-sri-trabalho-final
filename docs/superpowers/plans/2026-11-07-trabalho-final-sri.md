# Trabalho final SRI Implementation Plan

> **For agentic workers:** execute inline com a habilidade executing-plans; manter o registro de progresso neste projeto.

**Goal:** integrar as seis atividades e publicar o projeto acadêmico autorizado no GitHub com evidências verificadas.
**Architecture:** seis pastas de atividades, pacote ament_python para missão Nav2, scripts de execução e verificação e documentação de defesa. Experimentos históricos preservados por proveniência.
**Tech Stack:** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Webots R2025a, Python 3.12, Nav2, YOLO12.
**Spec:** docs/ESPECIFICACAO.md.

## Global Constraints

- Não alterar nem excluir as práticas originais.
- Nenhum segredo ou documento pessoal no GitHub; evidências técnicas selecionadas.
- Preservar tentativas malsucedidas e diferenciar auditoria de execução nova.
- A missão Nav2 só termina após quatro metas sucessivas confirmadas; interromper em rejeição, falha, timeout ou ausência de posição.
- README por atividade com as seis seções exigidas.

## Review Focus

- Frames de odom e map: comparar apenas após transformação TF no timestamp.
- Resultado da ação e chegada física: registrar ambos, sem confundir sucesso de chamada com sucesso da navegação.
- Meta rejeitada/abortada ou telemetria indisponível: impedir envio da próxima.
- Portabilidade: nenhum caminho pessoal obrigatório nos executores integrados.
- Evidências históricas: arquivos rastreáveis aos originais, sem reclassificá-los como novos ensaios.

## Task 1: inventário e integração das atividades 1–5

- [ ] Mapear código, assets necessários, dados, resultados e auditorias.
- [ ] Copiar somente recursos de execução e evidências técnicas; registrar origem e hash.
- [ ] Conferir as auditorias disponíveis e os contratos de execução das cópias.
- [ ] Completar cinco READMEs e instruções reproduzíveis.

## Task 2: missão Nav2

- [ ] Instalar as dependências ROS necessárias no WSL sem alterar as práticas.
- [ ] Escrever e executar testes de sequenciamento, falha e critérios de chegada antes da implementação.
- [ ] Implementar pacote sri_nav2_mission com configuração de quatro metas, cliente de ação e observador de odom/TF.
- [ ] Executar TurtleBot3/Gazebo/Nav2 e registrar quatro chegadas em sequência.
- [ ] Gerar trajetórias, métricas, logs e visualização explicativa.

## Task 3: projeto e publicação

- [ ] Criar README principal, matriz de requisitos, guia de defesa, dependências e verificação automatizada.
- [ ] Verificar links, sintaxe, testes e integridade das evidências; revisar o projeto completo.
- [ ] Criar o repositório GitHub privado autorizado e enviar a revisão validada.
- [ ] Conferir estado remoto e CI; registrar no projeto e Obsidian.
