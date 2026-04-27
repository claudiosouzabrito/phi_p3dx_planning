#include "planning_node.hpp"
#include <visualization_msgs/msg/marker_array.hpp>
#include <cmath>
#include <ctime>  
#include <cstdlib> 

using namespace std;

class RRT : public PlanningNode
{
public:
  RRT() : PlanningNode("RRT_cpp") {
    // Configuracao padrao dos markers de nos (esferas)
    final_nodes_marker_.header.frame_id = "map";
    final_nodes_marker_.header.stamp.sec = 0;
    final_nodes_marker_.header.stamp.nanosec = 0;
    final_nodes_marker_.ns = "tree_nodes";
    final_nodes_marker_.id = 2;  // ID único (diferente de nodes_marker_)
    final_nodes_marker_.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    final_nodes_marker_.action = visualization_msgs::msg::Marker::ADD;
    final_nodes_marker_.pose.orientation.w = 1.0;
    final_nodes_marker_.scale.x = 0.1;
    final_nodes_marker_.scale.y = 0.1;
    final_nodes_marker_.scale.z = 0.1;
    final_nodes_marker_.color.r = 0.0;
    final_nodes_marker_.color.g = 1.0;
    final_nodes_marker_.color.b = 0.0;
    final_nodes_marker_.color.a = 1.0;

    // Configuracao padrao dos markers de arestas (linhas)
    final_edges_marker_.header.frame_id = "map";
    final_edges_marker_.header.stamp.sec = 0;
    final_edges_marker_.header.stamp.nanosec = 0;
    final_edges_marker_.ns = "tree_edges";
    final_edges_marker_.id = 3;  // ID único (diferente de edges_marker_)
    final_edges_marker_.type = visualization_msgs::msg::Marker::LINE_LIST;
    final_edges_marker_.action = visualization_msgs::msg::Marker::ADD;
    final_edges_marker_.pose.orientation.w = 1.0;
    final_edges_marker_.scale.x = 0.02; // Espessura da linha
    final_edges_marker_.color.r = 0.0;
    final_edges_marker_.color.g = 0.5;
    final_edges_marker_.color.b = 0.0;
    final_edges_marker_.color.a = 1.0;

    final_nodes_marker_.points.clear();
    final_edges_marker_.points.clear();
  }

  double res;
  double origin_x;
  double origin_y;
  int width;
  int height;
  double gx;
  double gy;
  const double DIST_THRESHOLD = 0.25;     // metros
  const double DIST_THRESHOLD_trag = 0.1;     // metros
  visualization_msgs::msg::Marker final_nodes_marker_;
  visualization_msgs::msg::Marker final_edges_marker_;
  int final_iterator = 0;

  double distance_to_goal(geometry_msgs::msg::Point current_goal)
  {
    if (!has_goal()) {
      return std::numeric_limits<double>::infinity();
    }
    double dx = current_goal.x - x_;
    double dy = current_goal.y - y_;
    return std::hypot(dx, dy);
  }

  double angle_to_goal(geometry_msgs::msg::Point current_goal)
  {
    if (!has_goal()) {
      return 0.0;
    }
    double dx = current_goal.x - x_;
    double dy = current_goal.y - y_;
    double desired = std::atan2(dy, dx);
    double err = desired - theta_;
    return std::atan2(std::sin(err), std::cos(err));
  }
  
  private:
  rclcpp::TimerBase::SharedPtr marker_timer_;
  
  /**
   * @brief Exibe uma árvore de exemplo (RRT, etc) no RViz.
   *
   * Utiliza as configurações já estabelecidas na classe base (PlanningNode)
   * para marcações de nós (SPHERE_LIST) e arestas (LINE_LIST).
   * Neste exemplo, a função limpa os pontos anteriores e preenche 
   * novos pontos usando as coordenadas globais e absolutas baseadas 
   * na posição atual do robô, simulando um nó de origem e 3 nós filhos.
   */
  void publish_tree()
  {
    visualization_msgs::msg::MarkerArray marker_array;
    
    // Limpa os pontos anteriores
    nodes_marker_.points.clear();
    edges_marker_.points.clear();
    final_nodes_marker_.points.clear();
    final_edges_marker_.points.clear();
    
    //COLOCA A RAIZ NA LISTA DE PONTOS
    geometry_msgs::msg::Point raiz;
    raiz.x = x_;
    raiz.y = y_;
    raiz.z = -1.0;
    nodes_marker_.points.push_back(raiz);
    
    //DEFINE NUMERO DE PONTOS E STEP_SIZE
    int point_limit = 3000;
    double step_size = 0.5;

    //LAÇO PARA CADA PONTO
    int i = 0;
    while(i < point_limit){
      //FLAG DE COLISÃO
      bool coli = false;

      //GERA COORDENADAS ALEATORIAS
      double randallx = ((double)rand() / RAND_MAX * width) * res + origin_x;
      double randally = ((double)rand() / RAND_MAX * height) * res + origin_y;

      //DESCOBRE PONTO PAI
      int parent_idx = 0;
      double min_dist = sqrt(pow(width, 2) + pow(height, 2));
      for(int j = 0; j < nodes_marker_.points.size(); j++){
        double dist = sqrt(pow(randallx - nodes_marker_.points[j].x, 2) + pow(randally - nodes_marker_.points[j].y, 2));
        if(dist < min_dist){
          // RCLCPP_INFO(this->get_logger(), "\tdist vs min_dist: %f  -  %f", dist, min_dist);
          parent_idx = j;
          min_dist = dist;
        }
      }
      // RCLCPP_INFO(this->get_logger(), "parent_idx: %d", parent_idx);

      //CRIA NOVA COORDENADA COM BASE NO STEP_SIZE
      geometry_msgs::msg::Point parent_point = nodes_marker_.points[parent_idx];
      double angle = atan2(randally - parent_point.y, randallx - parent_point.x);
      double newx = parent_point.x + step_size * cos(angle);
      double newy = parent_point.y + step_size * sin(angle);

      // VERIFICA COLISÃO DE PONTO E ARESTA
      int num_steps = ceil(min_dist/res);
      for(int j = 0; j <= num_steps; j++){
        double var = (double) j/num_steps;
        double checkx = parent_point.x + var*(newx - parent_point.x);
        double checky = parent_point.y + var*(newy - parent_point.y);
        int col = (int)((checkx - origin_x) / res);
        int row = (int)((checky - origin_y) / res);
        int map_idx = row * width + col;
        int val = map_msg_->data[map_idx];
        if (val > 50 || val == -1){
          coli = true;
          break;
        }
      }
      if(coli) continue;

      //CRIA NOVO PONTO E ARESTA
      geometry_msgs::msg::Point new_point;
      new_point.x = newx;
      new_point.y = newy;
      new_point.z = (double)parent_idx;
      edges_marker_.points.push_back(parent_point);
      edges_marker_.points.push_back(new_point);
      nodes_marker_.points.push_back(new_point);
      
      // RCLCPP_INFO(this->get_logger(), "dist: %lf", sqrt(pow(newx - gx, 2) + pow(newy - gy, 2)));
      //VERIFICA SE CHEGOU NO FIM
      if(sqrt(pow(newx - gx, 2) + pow(newy - gy, 2)) <= DIST_THRESHOLD){
        int iterator = nodes_marker_.points.size() - 1;
        while(iterator > 0){
          geometry_msgs::msg::Point point = nodes_marker_.points[iterator];
          final_nodes_marker_.points.push_back(point);
          final_edges_marker_.points.push_back(point);
          iterator = point.z;
          final_edges_marker_.points.push_back(nodes_marker_.points[iterator]);
        }
        final_iterator = final_nodes_marker_.points.size() - 1;
        break;
      }

      // RCLCPP_INFO(this->get_logger(), "ponto colocado: %f e %f", randall.x, randall.y);
      i++;
    }


    marker_array.markers.push_back(nodes_marker_);
    marker_array.markers.push_back(edges_marker_);
    marker_array.markers.push_back(final_nodes_marker_);
    marker_array.markers.push_back(final_edges_marker_);

    marker_pub_->publish(marker_array);
  }

  /**
   * @brief Callback chamado automaticamente ao receber um novo objetivo (goal) do RViz.
   *
   * Verifica se as coordenadas do objetivo estão dentro dos limites do mapa e
   * correspondem a uma célula livre de obstáculos.
   */
  void on_goal() override
  {
    // Se não há um objetivo válido armazenado, ignora
    if (!has_goal()) return;
    
    // Se o mapa global ainda não foi recebido, não é possível validar o destino
    if (!map_msg_) {
      RCLCPP_WARN(this->get_logger(), "Novo goal recebido (nenhum mapa recebido ainda), ignorando.");
      clear_goal();
      stop();
      return;
    }

    // Obtém as coordenadas (em metros) do objetivo
    gx = std::get<0>(goal_);
    gy = std::get<1>(goal_);
    
    // Obtém os parâmetros do mapa (resolução, posição de origem, dimensões da grade)
    res = map_msg_->info.resolution;
    origin_x = map_msg_->info.origin.position.x;
    origin_y = map_msg_->info.origin.position.y;
    width = map_msg_->info.width;
    height = map_msg_->info.height;

    // Converte as coordenadas físicas do mundo (x, y) para índices espaciais (coluna, linha) na matriz do mapa
    int col = (int)((gx - origin_x) / res);
    int row = (int)((gy - origin_y) / res);

    // Confirma se o nó/célula alvo está dentro das margens conhecidas do mapa
    if (col >= 0 && col < width && row >= 0 && row < height) {
      // Como map_msg_->data é um vetor 1D, calcula o índice linear
      int idx = row * width + col;
      int val = map_msg_->data[idx];
      
      // Verifica o custo de ocupação da célula:
      // - 0 indica totalmente livre
      // - 100 indica totalmente ocupado
      // - -1 indica área desconhecida
      // Consideramos > 50 como obstáculo
      if (val > 50 || val == -1) {
        RCLCPP_WARN(this->get_logger(), "Goal ocupado ou desconhecido (custo=%d). Ignorando...", val);
        clear_goal(); // Reseta o objetivo se for inválido
        stop();       // Garante que o robô não tente ir para um ponto perigoso
      } else {
        RCLCPP_INFO(this->get_logger(), "Novo goal recebido e e livre (custo=%d)! Iniciando...", val);
        publish_tree();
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
    
    if (!final_iterator) {
      stop();
      return;
    }

    geometry_msgs::msg::Point current_goal = final_nodes_marker_.points[final_iterator];
    // RCLCPP_INFO(this->get_logger(), "currentgoal = %lf - %lf", current_goal.x, current_goal.y);

    double dist_to_goal = distance_to_goal(current_goal);
    double angle_err = angle_to_goal(current_goal);
    double front_dist = get_front_distance();

    // Thresholds
    const double ANGLE_THRESHOLD = 0.3;    // radianos (~17 graus)
    const double OBSTACLE_THRESHOLD = 0.5; // metros

    // RCLCPP_INFO(this->get_logger(), "dist_to_goal = %lf", dist_to_goal);
    if (dist_to_goal < DIST_THRESHOLD_trag) {
      // Objetivo alcançado
      // clear_goal();
      // stop();
      RCLCPP_INFO(this->get_logger(), "Objetivo alcançado!");
      final_iterator--;
      return;
    }

    if (front_dist < OBSTACLE_THRESHOLD) {
      // Obstáculo à frente, parar
      stop();
      // RCLCPP_WARN(this->get_logger(), "Obstáculo à frente, parando.");
      return;
    }

    // RCLCPP_INFO(this->get_logger(), "angle_err = %lf", angle_err);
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
  std::srand(static_cast<unsigned int>(std::time(nullptr)));
  rclcpp::spin(std::make_shared<RRT>());
  rclcpp::shutdown();
  return 0;
}