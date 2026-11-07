#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist
import math

class ControladorTartaruga(Node):
    """
    Nó para controlar a turtlesim usando um controlador PID implementado manualmente.
    """
    def __init__(self):
        # Inicializa o nó com um nome
        super().__init__('controlador_tartaruga_pid')

        # Posição alvo (Setpoint) que queremos alcançar
        self.alvo_x = 6.0
        self.alvo_y = 6.0
        self.get_logger().info(f"Alvo definido em: ({self.alvo_x}, {self.alvo_y})")

        # Armazena a posição atual da tartaruga
        self.pose_atual = Pose()
        # Flag para verificar se já recebemos a primeira mensagem de posição
        self.pose_pronta = False

        # --- Ganhos do Controlador ---
        self.ganho_kp_angular = 6.0  # Ganho Proporcional
        self.ganho_ki_angular = 0.0  # Ganho Integral
        self.ganho_kd_angular = 0.1  # Ganho Derivativo
        self.ganho_kp_linear = 1.5   # Ganho Proporcional para velocidade linear

        # --- Variáveis de estado do PID ---
        self.soma_erro_angular = 0.0      # Acumulador para o Termo Integral
        self.ultimo_erro_angular = 0.0    # Armazena o erro anterior para o Termo Derivativo
        self.periodo_loop_controle = 0.1  # Período do timer em segundos (10Hz)

        # --- Configuração do ROS 2 ---
        self.publicador_velocidade = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.inscricao_pose = self.create_subscription(
            Pose,
            '/turtle1/pose',
            self.callback_da_pose,
            10)
        
        # Timer que chama a função 'loop_de_controle' repetidamente
        self.timer_controle = self.create_timer(self.periodo_loop_controle, self.loop_de_controle)

    def callback_da_pose(self, mensagem):
        """
        Função chamada toda vez que uma nova mensagem de Pose é recebida.
        """
        self.pose_atual = mensagem
        self.pose_pronta = True

    def loop_de_controle(self):
        """
        Loop principal de controle. É aqui que a lógica do PID é executada.
        """
        if not self.pose_pronta:
            self.get_logger().info('Aguardando a primeira mensagem de pose da tartaruga...')
            return

        # --- 1. Cálculo do Erro ---
        # Calcula a distância euclidiana até o alvo
        erro_distancia = math.sqrt(
            (self.alvo_x - self.pose_atual.x)**2 +
            (self.alvo_y - self.pose_atual.y)**2
        )

        # Calcula o ângulo que a tartaruga deveria ter para apontar para o alvo
        angulo_desejado = math.atan2(
            self.alvo_y - self.pose_atual.y,
            self.alvo_x - self.pose_atual.x
        )
        
        # Calcula a diferença entre o ângulo desejado e o atual
        erro_angular = angulo_desejado - self.pose_atual.theta

        # Normaliza o erro angular para o intervalo [-pi, pi]
        # Isso evita que a tartaruga dê uma volta completa desnecessariamente
        while erro_angular > math.pi:
            erro_angular -= 2 * math.pi
        while erro_angular < -math.pi:
            erro_angular += 2 * math.pi


        # --- 2. Lógica de Parada ---
        if erro_distancia < 0.1:
            self.get_logger().info('Alvo alcançado com sucesso!')
            mensagem_parada = Twist()
            self.publicador_velocidade.publish(mensagem_parada)
            self.timer_controle.cancel() # Para o loop de controle
            return
            
        # --- 3. Cálculo Manual da Ação de Controle (PID) ---
        # Controlador P para velocidade LINEAR
        velocidade_linear = self.ganho_kp_linear * erro_distancia
        velocidade_linear = min(velocidade_linear, 2.0) 
        
        # Controlador PID para velocidade ANGULAR
        # Termo Proporcional
        termo_p = self.ganho_kp_angular * erro_angular
        
        # Termo Integral
        self.soma_erro_angular += erro_angular * self.periodo_loop_controle
        termo_i = self.ganho_ki_angular * self.soma_erro_angular
        
        # Termo Derivativo
        diferenca_erro = erro_angular - self.ultimo_erro_angular
        termo_d = self.ganho_kd_angular * (diferenca_erro / self.periodo_loop_controle)
        self.ultimo_erro_angular = erro_angular # Guarda o erro atual para a próxima iteração
        
        # Ação de controle final é a soma dos três termos
        velocidade_angular = termo_p + termo_i + termo_d

        # --- 4. Publicação da Ação de Controle ---
        mensagem_controle = Twist()
        
        # A tartaruga só avança se estiver razoavelmente alinhada com o alvo
        if abs(erro_angular) < math.pi / 4: # Menos de 45 graus de erro
            mensagem_controle.linear.x = velocidade_linear
        else:
            mensagem_controle.linear.x = 0.0 # Se não, ela primeiro gira no lugar
            
        mensagem_controle.angular.z = velocidade_angular
        self.publicador_velocidade.publish(mensagem_controle)

def main(args=None):
    rclpy.init(args=args)
    no_controlador = ControladorTartaruga()
    rclpy.spin(no_controlador)
    
    no_controlador.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()