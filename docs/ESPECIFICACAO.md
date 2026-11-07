# Trabalho final - Sistemas Robóticos Inteligentes

Autor: Andrei Dal Canton do Amaral. Professor: Marco Antonio Simões Teixeira.

Escopo autorizado em 07/11/2026: conferir as atividades 1–5 existentes, executar Nav2 com quatro destinos sequenciais e criar um projeto GitHub profissional com código, READMEs e evidências. A entrega ao AVA e a defesa serão registradas quando ocorrerem.

## Requisitos

1. ROS 2/turtlesim: tópicos, observador de pose, quadrado e alvo XY.
2. TurtleBot3/LiDAR: processamento, conversão cartesiana, gráfico e desvio reativo com velocidade definida.
3. TF2: árvore de referenciais, transformação do LiDAR e acumulação em odom.
4. PID e Fuzzy: posição, combinação com desvio e alternância por distância LiDAR.
5. Visão: detecção em imagens/vídeos e discussão dos resultados.
6. Nav2: TurtleBot3 simulado, localização/navegação, pacote ROS 2 com quatro destinos, monitoramento de posição e envio sequencial após chegada.

README principal e um por atividade, todos com objetivo, desenvolvimento, descrição do código, instalação/execução, evidências e discussão. Código/configuração/recursos disponíveis para reprodução. Defesa com demonstração e explicação das decisões. O enunciado dispensa relatório PDF.

## Decisões de implementação

- Preservar fontes originais. Integrar cópias selecionadas e registrar origem/hashes. Excluir ambientes Python, caches e instaladores.
- Manter separados os experimentos históricos Gazebo, Webots e turtlesim.
- Novo Nav2: ROS 2 Jazzy, Gazebo Harmonic, TurtleBot3 oficial; quatro metas em map, monitoramento de odom transformada para map e resultado da ação NavigateToPose. Uma meta ativa de cada vez.
- Registrar tentativas e falhas; sucesso exige quatro resultados SUCCEEDED e chegada medida dentro da tolerância, além da ordem correta de envio.
- Repositório pessoal andreiamaral/pucpr-sri-trabalho-final, privado inicialmente. Acesso do professor e envio ao AVA permanecem etapas distintas.
- Nenhum resultado de simulação será apresentado como execução em hardware físico.
