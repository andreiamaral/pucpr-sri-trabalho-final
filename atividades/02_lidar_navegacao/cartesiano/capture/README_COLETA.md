# Coleta LiDAR — prática SRI03, 18/10/2026

## Origem e execução

As leituras de `../dados/laserscan_gazebo_20scans.json` foram recebidas de uma execução local do **Gazebo Sim 8.15.0 (Harmonic)** por meio do **ROS 2 Jazzy**, no Ubuntu 24.04 do WSL. São medições simuladas, não medições de um sensor físico nem valores calculados manualmente para desenhar um cenário. Não houve instalação de componentes, acesso a hardware de robô ou download de modelos.

O arquivo `lidar_pratica.sdf` define um cenário local autossuficiente. O `gazebo/world_demo_local.sdf` existente foi consultado, mas contém apenas duas latas e não tem LiDAR; por isso permaneceu intacto. A configuração de sensor segue a estrutura do exemplo local `gazebo/tutorials/sensors/sensor_tutorial.sdf`, com mundo simplificado e estático para validar a conversão polar–cartesiana.

O servidor rodou sem interface gráfica, com `--headless-rendering` e `LIBGL_ALWAYS_SOFTWARE=1`. O tipo de sensor é `gpu_lidar`, mas esta execução **não demonstra aceleração pela RTX**: foi solicitada renderização por software. Não há ruído de sensor configurado.

## Sensor e cenário

| Parâmetro | Valor configurado |
|---|---|
| Pose no mundo, XYZ / RPY | `(0, 0, 0,3) m / (0, 0, 0) rad` |
| Frame recebido | `lidar_estatico/sensor_link/gpu_lidar` |
| Plano da varredura | Horizontal, `z = 0,3 m` |
| Convenção de eixos | X para frente, Y para a esquerda, Z para cima |
| Abertura horizontal | De `−π` a `+π` rad |
| Feixes | 720 por scan, resolução horizontal 1 |
| Alcance | 0,1 a 12 m |
| Atualização | 10 Hz |
| Tópico exclusivo | `/mestrado_lidar_20261018/scan` |
| Tipo ROS | `sensor_msgs/msg/LaserScan` |
| Bridge | Somente Gazebo → ROS |

O yaw é zero. Assim, as coordenadas XY no frame do sensor coincidem com XY no mundo nesta configuração específica. Os extremos angulares incluem as direções −π e +π; portanto, o incremento deve ser o valor recebido, não `2π/720` arbitrariamente. Os valores da mensagem usam precisão `float32`; não substituir pelos valores nominais do SDF durante a conversão.

Todas as geometrias estão alinhadas aos eixos e têm altura de 1 m, com centro Z = 0,5 m:

| Obstáculo | Centro XY (m) | Dimensões XY (m) | Faces internas / limites XY |
|---|---|---|---|
| Parede esquerda | `(0; 3,1)` | `8,2 × 0,2` | Face interna `y = 3`, X entre −4,1 e 4,1 |
| Parede direita | `(0; −3,1)` | `8,2 × 0,2` | Face interna `y = −3`, X entre −4,1 e 4,1 |
| Parede traseira | `(−4,1; 0)` | `0,2 × 6,4` | Face interna `x = −4`, Y entre −3,2 e 3,2 |
| Caixa frontal | `(3; 0)` | `1 × 1` | X entre 2,5 e 3,5; Y entre −0,5 e 0,5 |
| Caixa diagonal | `(1,5; 1,5)` | `0,8 × 0,8` | X e Y entre 1,1 e 1,9 |

A frente da sala é aberta. Algumas direções não encontram um obstáculo até o alcance máximo e retornam infinito positivo. As caixas ocultam parte das paredes; não é esperado que um scan reconstrua as faces escondidas dos objetos.

## Resultado bruto preservado

- 20 mensagens completas, cada uma com 720 distâncias e 720 intensidades.
- 14.400 distâncias: **12.680 finitas** e **1.720 infinitos positivos**.
- Em cada scan: **634 retornos finitos** e **86 sem retorno finito**.
- Distâncias finitas entre **1,558694 e 5,050962 m**.
- Carimbos de tempo simulados entre 1,0 e 2,9 s, com intervalo de 0,1 s.
- As 20 listas de distâncias são idênticas. Isso é coerente com cenário/sensor estáticos e ausência de ruído; são repetições do mesmo cenário, não 20 cenas independentes.
- `time_increment` e `scan_time` chegaram como zero pelo bridge. Foram preservados; a taxa de 10 Hz foi conferida pelas diferenças dos carimbos de tempo, não calculada a partir desses dois campos.
- O coletor descarta mensagens durante 1 s de tempo de parede após a primeira recepção e impõe timeout de 70 s. Quantidade descartada, horários UTC e tempos de recepção estão no campo `source` do JSON.

`Infinity`, `-Infinity` e `NaN` são codificados como strings quando aparecem, para produzir JSON estrito sem perder a distinção entre essas condições. Nesta coleta apareceu apenas `Infinity`. Não houve substituição de infinito por `range_max` nem truncamento da lista de feixes.

## Evidências e validação

- `source_config.json`: configuração, poses, obstáculos, versões, ambiente e hashes usados na execução.
- `run_metadata.json`: comandos, horários, resultado do coletor e encerramento de subprocessos.
- `collector.log`: recepção dos 20 scans, número de feixes e carimbos de tempo.
- `topic_type.log` e `topic_info.log`: tipo e publicação do tópico. A consulta detalhada terminou após a coleta, por isso pode mostrar zero assinantes; o coletor já havia encerrado normalmente.
- `gazebo.log`, `bridge.log`, `gazebo_topics.log`: origem dos dados e bridge.
- `sdf_validation.log`: validação estrutural do mundo.
- `package_versions.log` e `system.log`: versões dos pacotes e ambiente Linux.
- `cleanup_verification.json`: conferência de que os três grupos de processos criados não tinham processos remanescentes.
- `capture_verification.json`: **11 verificações aprovadas**, totais brutos e hashes SHA-256.

O coletor assina com `qos_profile_sensor_data`: BEST_EFFORT, VOLATILE, KEEP_LAST, depth 5. O publisher do bridge foi observado com RELIABLE/VOLATILE, compatível com esse assinante. O ambiente usa domínio ROS **187**, Gazebo partition exclusivo e descoberta em localhost. O CLI foi chamado com `--no-daemon` para não deixar um daemon ROS em segundo plano. O aviso de depreciação de `ROS_LOCALHOST_ONLY` foi preservado nos logs; esse parâmetro foi honrado pelo runtime durante a execução.

## Repetição

`run_capture.py` inicia o mundo, o bridge e o coletor, escreve os registros e encerra apenas os grupos de processos que ele criou. `collect_laserscan.py` preserva os campos das mensagens e `verify_capture.py` valida a estrutura e a proveniência.

Antes de repetir, crie uma pasta de execução nova, copiando os três scripts e o SDF para uma subpasta `capture`, com a subpasta irmã `dados` vazia. O runner usa nomes fixos de saída; repeti-lo nesta pasta substituiria a evidência atual. No terminal WSL da pasta nova:

```bash
source /opt/ros/jazzy/setup.bash
python3 run_capture.py
```

A conversão cartesiana, os gráficos e o registro acadêmico ficam na pasta principal da prática, separados das mensagens brutas aqui preservadas.
