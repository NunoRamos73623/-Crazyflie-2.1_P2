#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from crazyflie_interfaces.msg import Position
import math

class EnxameBlindado(Node):
    def __init__(self, num_drones=5):
        super().__init__('enxame_blindado')
        self.num_drones = num_drones
        
        #Rover
        self.rover_x = 0.0
        self.rover_y = 0.0
        self.tem_rover = False
        
        # informação de CADA drone (0 a 4)
        self.posicoes_reais = [{'x': 0.0, 'y': 0.0} for _ in range(num_drones)]
        self.tem_drone = [False] * num_drones
        self.origens = [{'x': 0.0, 'y': 0.0} for _ in range(num_drones)]
        self.gravou_origem = [False] * num_drones
        self.cenouras = [{'x': 0.0, 'y': 0.0} for _ in range(num_drones)]
        
        self.ciclos = 0
        
        # Subscrever ao Rover 
        self.sub_rover = self.create_subscription(Point, '/AGV/pose', self.rover_callback, 10)
        
        # Subscrever e Publicar para os 5 Drones
        self.subs_drones = []
        self.pubs_drones = []
        
        for i in range(num_drones):
            drone_id = i + 1 # cf_1, cf_2, etc.
            
            # saber de qual drone veio a mensagem
            sub = self.create_subscription(
                PoseStamped, f'/cf_{drone_id}/pose', 
                lambda msg, idx=i: self.drone_callback(msg, idx), 10)
            self.subs_drones.append(sub)
            
            pub = self.create_publisher(Position, f'/cf_{drone_id}/cmd_position', 10)
            self.pubs_drones.append(pub)
            
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(f'🐝 Enxame Iniciado: {num_drones} drones em formação!')

    def rover_callback(self, msg):
        self.rover_x = float(msg.x)
        self.rover_y = float(msg.y)
        self.tem_rover = True

    def drone_callback(self, msg, idx):
        # idx número do drone na lista (0 para cf_1, 4 para cf_5)
        if not self.gravou_origem[idx]:
            self.origens[idx]['x'] = float(msg.pose.position.x)
            self.origens[idx]['y'] = float(msg.pose.position.y)
            self.cenouras[idx]['x'] = self.origens[idx]['x']
            self.cenouras[idx]['y'] = self.origens[idx]['y']
            self.gravou_origem[idx] = True
        
        self.posicoes_reais[idx]['x'] = float(msg.pose.position.x)
        self.posicoes_reais[idx]['y'] = float(msg.pose.position.y)
        self.tem_drone[idx] = True

    def control_loop(self):
        # Só arranca quando o carro e TODOS os 5 drones estiverem a comunicar
        if not self.tem_rover or not all(self.tem_drone):
            return
            
        self.ciclos += 1
        max_step = 0.005 # O mesmo limite de segurança de 0.1 m/s

        # dar ordens a cada um dos drones, um por um
        for i in range(self.num_drones):
            cmd = Position()
            cmd.yaw = 0.0
            cmd.header.frame_id = "world"
            
            # FASE 1: O Elevador para todos
            if self.ciclos < 80:
                cmd.x = self.origens[i]['x']
                cmd.y = self.origens[i]['y']
                cmd.z = 2.5 + (i * 0.2) # Escada de altitude (2.5m, 2.7m, 2.9m...)
                self.pubs_drones[i].publish(cmd)
                continue # Salta para o próximo drone
            
            # FASE 2: A Formação em Cadeia
            if i == 0:
                # cf_1 tem como alvo as coordenadas do carro
                alvo_x = self.rover_x
                alvo_y = self.rover_y
                margem_seguranca = 0.0 # Pode chegar mesmo a cima do carro
            else:
                # Os Seguidores têm como alvo a posição REAL do drone da frente (i-1)
                alvo_x = self.posicoes_reais[i-1]['x']
                alvo_y = self.posicoes_reais[i-1]['y']
                margem_seguranca = 1.0 # Pára a 1 metro de distância do da frente
            
            # perseguição para o drone atual (i)
            dx = alvo_x - self.cenouras[i]['x']
            dy = alvo_y - self.cenouras[i]['y']
            distancia = math.sqrt(dx**2 + dy**2)
            
            # Só se mexe se estiver mais longe que a margem de segurança
            if distancia > margem_seguranca:
                erro = distancia - margem_seguranca
                passo = min(max_step, erro) # Nunca dá um passo maior que o max_step
                
                self.cenouras[i]['x'] += (dx / distancia) * passo
                self.cenouras[i]['y'] += (dy / distancia) * passo
            
            cmd.x = self.cenouras[i]['x']
            cmd.y = self.cenouras[i]['y']
            cmd.z = 2.5 + (i * 0.2) # Mantém a escada de altitude
            
            self.pubs_drones[i].publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    enxame = EnxameBlindado(num_drones=5)
    rclpy.spin(enxame)
    enxame.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

