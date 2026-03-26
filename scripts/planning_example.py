#!/usr/bin/env python3
"""
Exemplo simples de navegação usando mapa para planejamento de trajetória.

Este script implementa uma navegação simples: antes de iniciar, verifica no mapa global
se o objetivo é válido (livre de obstáculos). Se for livre, gira para alinhar 
com o objetivo e depois anda em linha reta, parando caso o sensor detecte um obstáculo à frente.
"""

import math
import rclpy
from phi_p3dx_planning.main import PlanningNode


class PlanningExample(PlanningNode):
    """
    Planejador de exemplo: valida o goal no mapa global, gira para o goal, anda em frente, e evita colisão.
    """

    def __init__(self):
        super().__init__(node_name='planning_example_navigator', timer_period=0.1)

        # Parâmetros do controle
        self.front_threshold = 0.5  # Distância para parar por obstáculo (m)
        self.angle_threshold = math.radians(5.0)  # Ângulo para considerar alinhado (graus)
        self.linear_speed = 0.2    # Velocidade linear (m/s)
        self.angular_speed = 0.1   # Velocidade angular (rad/s)

    def on_goal(self) -> None:
        """Chamado quando um novo goal é definido."""
        if self.goal is None:
            return
            
        if self.map_msg is None:
            self.get_logger().warn('Novo goal recebido (nenhum mapa recebido ainda), ignorando.')
            self.goal = None
            self.stop()
            return

        x, y = self.goal
        res = self.map_msg.info.resolution
        origin_x = self.map_msg.info.origin.position.x
        origin_y = self.map_msg.info.origin.position.y
        width = self.map_msg.info.width
        height = self.map_msg.info.height

        col = int((x - origin_x) / res)
        row = int((y - origin_y) / res)

        if 0 <= col < width and 0 <= row < height:
            idx = row * width + col
            val = self.map_msg.data[idx]
            
            # Considera-se val > 50 como obstáculo ou -1 como desconhecido
            if val > 50 or val == -1:
                self.get_logger().warn(f'Goal ocupado ou desconhecido (custo={val}). Ignorando...')
                self.goal = None
                self.stop()
            else:
                self.get_logger().info(f'Novo goal recebido e é livre (custo={val})! Iniciando...')
        else:
            self.get_logger().warn('Goal fora dos limites do mapa. Ignorando...')
            self.goal = None
            self.stop()

    def _control_loop(self) -> None:
        """Loop de controle"""
        if not self.has_goal():
            self.stop()
            return

        if not self.has_laser_data():
            self.stop()
            return
        
        # Checa se esta proximo do objetivo
        if self.distance_to_goal() < self.front_threshold:
            self.clear_goal()
            self.stop()
            return

        # Calcular ângulo para o objetivo
        angle_err = self.angle_to_goal()
        self.get_logger().info(f'Angulo para objetivo={math.degrees(angle_err):.1f}°')


        if abs(angle_err) > self.angle_threshold:
            # Girar para alinhar
            w = self.angular_speed 
            if angle_err > 0:
                w = self.angular_speed 
            else:
                w = -self.angular_speed
            self.publish_velocity(0.0, w)
            self.get_logger().info(f'Girando: vel angular={w:.1f}')
        else:

            # Verificar obstáculo à frente
            front_dist = self.get_front_distance()
            if front_dist < self.front_threshold:
                self.stop()
                self.get_logger().info('Obstáculo à frente: parando.')
                return


            # Andar em frente
            self.publish_velocity(self.linear_speed, 0.0)
            self.get_logger().info('Andando em frente.')


def main(args=None):
    rclpy.init(args=args)
    navigator = PlanningExample()
    rclpy.spin(navigator)
    navigator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()