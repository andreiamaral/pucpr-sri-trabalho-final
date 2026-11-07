%%Coleta a informação do tópico no ROS2
node = ros2node("matlab_pose_reader");
sub  = ros2subscriber(node, "/turtle1/pose_para_matlab", "geometry_msgs/Vector3");
pub_vel = ros2publisher(node, "/turtle1/cmd_vel", "geometry_msgs/Twist");
msg_vel = ros2message(pub_vel);

[msg, stamp] = receive(sub, 5);       
fprintf('[%s] x=%.3f, y=%.3f, theta=%.3f rad\n', string(stamp), msg.x, msg.y, msg.z);

alvo = [0.0, 0.0];
distancia_minima = 0.2;
rate = ros2rate(node, 10); 

distancia_atual = inf;
while distancia_atual > distancia_minima
    [msg, stamp] = receive(sub, 5);           % timeout 5 s
    fprintf('[%s] x=%.3f, y=%.3f, theta=%.3f rad\n', string(stamp), msg.x, msg.y, msg.z);
    pose_atual_x = msg.x;
    pose_atual_y = msg.y;
    pose_atual_theta = msg.z; % O ângulo está no campo Z
    
    %%Calcula os erros
    distancia_atual = norm(alvo - [pose_atual_x, pose_atual_y]);
    angulo_desejado = atan2(alvo(2) - pose_atual_y, alvo(1) - pose_atual_x);
    erro_angular = angulo_desejado - pose_atual_theta;
    erro_angular = atan2(sin(erro_angular), cos(erro_angular));
    
    % %%Aplicando Fuzzy - Iremos criar juntos!
    % entradas = [distancia_atual, erro_angular];
    % saidas = evalfis(fis, entradas);


    % Atualiza a posição do robô com base nos erros calculados
    velocidade_linear = 0.5 * distancia_atual % Proporcional à distância
    velocidade_angular = 2.0 * erro_angular    % Proporcional ao erro angular

    % Publica as velocidades no tópico correspondente
    msg_vel.linear.x = velocidade_linear;
    msg_vel.angular.z = velocidade_angular;
    msg_vel.linear
    send(pub_vel, msg_vel);
    
    waitfor(rate);
end