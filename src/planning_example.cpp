#include "planning_node.hpp"

/**
 * @brief Exemplo simples de planejamento em C++ que consulta o mapa.
 *
 * Esta classe verifica o mapa global antes de aceitar um objetivo. Se livre,
 * implementa um algoritmo básico: vira em direção ao objetivo,
 * anda em linha reta se alinhado, e para se houver obstáculo à frente.
 *
 * Thresholds configuráveis:
 * - DIST_THRESHOLD: Distância para considerar objetivo atingido (0.1 m).
 * - ANGLE_THRESHOLD: Ângulo para considerar alinhado (0.1 rad ~ 5.7°).
 * - OBSTACLE_THRESHOLD: Distância para detectar obstáculo (0.5 m).
 */
class PlanningExample : public PlanningNode
{
public:
  PlanningExample() : PlanningNode("planning_example_cpp") {}

private:
  void on_goal() override
  {
    if (!has_goal()) return;
    
    if (!map_msg_) {
      RCLCPP_WARN(this->get_logger(), "Novo goal recebido (nenhum mapa recebido ainda), ignorando.");
      clear_goal();
      stop();
      return;
    }

    double gx = std::get<0>(goal_);
    double gy = std::get<1>(goal_);
    double res = map_msg_->info.resolution;
    double origin_x = map_msg_->info.origin.position.x;
    double origin_y = map_msg_->info.origin.position.y;
    int width = map_msg_->info.width;
    int height = map_msg_->info.height;

    int col = static_cast<int>((gx - origin_x) / res);
    int row = static_cast<int>((gy - origin_y) / res);

    if (col >= 0 && col < width && row >= 0 && row < height) {
      int idx = row * width + col;
      int val = map_msg_->data[idx];
      
      if (val > 50 || val == -1) {
        RCLCPP_WARN(this->get_logger(), "Goal ocupado ou desconhecido (custo=%d). Ignorando...", val);
        clear_goal();
        stop();
      } else {
        RCLCPP_INFO(this->get_logger(), "Novo goal recebido e e livre (custo=%d)! Iniciando...", val);
      }
    } else {
      RCLCPP_WARN(this->get_logger(), "Goal fora dos limites do mapa. Ignorando...");
      clear_goal();
      stop();
    }
  }
  /**
   * @brief Loop de controle executado a 20 Hz.
   *
   * Implementa a lógica de planejamento local: verifica objetivo, calcula erros,
   * decide entre virar, andar ou parar.
   */
  void control_loop() override
  {
    if (!has_goal()) {
      stop();
      return;
    }

    double dist_to_goal = distance_to_goal();
    double angle_err = angle_to_goal();
    double front_dist = get_front_distance();

    // Thresholds
    const double DIST_THRESHOLD = 0.1;     // metros
    const double ANGLE_THRESHOLD = 0.1;    // radianos (~5.7 graus)
    const double OBSTACLE_THRESHOLD = 0.5; // metros

    if (dist_to_goal < DIST_THRESHOLD) {
      // Objetivo alcançado
      clear_goal();
      stop();
      RCLCPP_INFO(this->get_logger(), "Objetivo alcançado!");
      return;
    }

    if (front_dist < OBSTACLE_THRESHOLD) {
      // Obstáculo à frente, parar
      stop();
      RCLCPP_WARN(this->get_logger(), "Obstáculo à frente, parando.");
      return;
    }

    if (std::abs(angle_err) > ANGLE_THRESHOLD) {
      // Virar em direção ao objetivo
      double w = (angle_err > 0) ? 0.5 : -0.5; // velocidade angular
      publish_velocity(0.0, w);
    } else {
      // Andar em linha reta
      publish_velocity(0.2, 0.0); // velocidade linear
    }
  }
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlanningExample>());
  rclcpp::shutdown();
  return 0;
}