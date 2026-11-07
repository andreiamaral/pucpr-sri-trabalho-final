# Preparação para demonstração e defesa

Para cada atividade, Andrei deverá explicar: **problema → entrada → processamento → saída → medida do resultado → limitação**. Esta é uma organização de estudo; o enunciado não fixa a duração da defesa prática.

| Atividade | Explicação e demonstração | Pergunta para treinar |
|---|---|---|
| ROS 2 | Abrir nós/tópicos, mostrar pose e controlador, executar quadrado e alvo. | Por que aguardar o alinhamento antes de avançar? O que muda ao diminuir a tolerância? |
| LiDAR | Mostrar `ranges`, ângulo de um feixe, filtro, XY e a decisão por setores. | Por que um retorno infinito não representa um obstáculo distante conhecido? Em que momento a velocidade é zero? |
| TF2 | Desenhar árvore, explicar offsets, transformar um ponto e mostrar mapa em odom. | Por que usar a transformação no timestamp do scan? O que acontece se misturar `map` e `odom`? |
| PID/Fuzzy | Localizar ganhos, pertinências, regras e a condição de troca no código. | Qual é o papel de P, I e D? Como evitar troca rápida entre PID e Fuzzy perto do limiar? |
| Visão | Mostrar imagem, caixas, classe, confiança, rótulo e erro de detecção. | Qual a diferença entre precisão e recall? O que os 78 boxes no replay significam? |
| Nav2 | Iniciar pilha; mostrar uma meta ativa, posição, resultado e envio da próxima. | Por que esperar o lifecycle active? Por que SUCCEEDED sozinho não é a verificação completa da posição? |

## Antes da defesa

1. Reproduzir os comandos no mesmo ambiente que será apresentado.
2. Confirmar dependências, display gráfico e recursos locais; não depender de download de última hora.
3. Abrir os READMEs e os arquivos centrais de cada implementação.
4. Ter o gráfico, as imagens e os logs disponíveis caso precise explicar uma execução anterior.
5. Saber distinguir simulação, odometria, localização e pose verdadeira do simulador.
6. Experimentar mudanças pequenas em cópia de configuração: alvo, ganho, tolerância, limiar Fuzzy e confiança do detector. Prever o efeito antes de executar.

## O que precisa ser dito com precisão

- O controlador inicial do turtlesim é proporcional. O PID completo foi implementado separadamente no TurtleBot3.
- Mapa acumulado em odom não é SLAM. O mapa Nav2 deste cenário é conhecido e gerado da geometria.
- Os modelos de quatro rodas e o Burger não são o mesmo robô.
- O teste YOLO usa imagens retidas e replay, sem câmera ao vivo ou robô físico.
- A pose verdadeira do Gazebo é avaliação, não entrada do controlador de missão.
- As falhas iniciais de configuração e de lifecycle do Nav2 foram preservadas e corrigidas; saber explicar a causa e a mudança.
- A existência de evidências no GitHub não é comprovante de envio ao AVA ou de aprovação pelo professor.
