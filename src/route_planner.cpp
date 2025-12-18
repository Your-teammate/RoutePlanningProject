#include "route_planner.h"
#include <algorithm>

RoutePlanner::RoutePlanner(RouteModel &model, float start_x, float start_y, float end_x, float end_y): m_Model(model) {
    // Convert inputs to percentage:
    start_x *= 0.01;
    start_y *= 0.01;
    end_x *= 0.01;
    end_y *= 0.01;

    RoutePlanner::start_node = &(RoutePlanner::m_Model.FindClosestNode(start_x, start_y));
    RoutePlanner::end_node = &(RoutePlanner::m_Model.FindClosestNode(end_x, end_y));
 //
}

float RoutePlanner::CalculateHValue(RouteModel::Node const *node) {
    return node->RouteModel::Node::distance(*RoutePlanner::end_node);
}

void RoutePlanner::AddNeighbors(RouteModel::Node *current_node) {
    current_node->RouteModel::Node::FindNeighbors();
    for (RouteModel::Node* neighbor : current_node->neighbors) {
        neighbor->parent = current_node;
        neighbor->h_value = RoutePlanner::CalculateHValue(neighbor);
        neighbor->g_value = current_node->g_value + neighbor->RouteModel::Node::distance(*current_node);
        RoutePlanner::open_list.push_back(neighbor);
        neighbor->visited = true;
    }
}

bool Compare(const RouteModel::Node *node1, const RouteModel::Node *node2) {
    return (node1->g_value + node1->h_value) > (node2->g_value + node2->h_value);
}

RouteModel::Node *RoutePlanner::NextNode() {
    std::sort(RoutePlanner::open_list.begin(), RoutePlanner::open_list.end(), Compare);
    RouteModel::Node* next_node = RoutePlanner::open_list.back();
    RoutePlanner::open_list.pop_back();
    return next_node;
}

std::vector<RouteModel::Node> RoutePlanner::ConstructFinalPath(RouteModel::Node *current_node) {
    // Create path_found vector
    distance = 0.0f;
    std::vector<RouteModel::Node> path_found;

    path_found.push_back(*current_node);
    while (current_node->parent != nullptr) {
        distance += current_node->RouteModel::Node::distance(*(current_node->parent));
        path_found.push_back(*(current_node->parent));
        current_node = current_node->parent;
    }
    
    std::reverse(path_found.begin(), path_found.end());
    distance *= m_Model.MetricScale(); // Multiply the distance by the scale of the map to get meters.
    return path_found;

}

void RoutePlanner::AStarSearch() {
    RouteModel::Node *current_node = nullptr;

    current_node = RoutePlanner::start_node;
    current_node->visited = true;
    RoutePlanner::open_list.push_back(current_node);
    while (RoutePlanner::open_list.size() > 0) {
        RoutePlanner::AddNeighbors(current_node);
        current_node = RoutePlanner::NextNode();
        if (current_node->h_value == 0) {
            RoutePlanner::m_Model.path = RoutePlanner::ConstructFinalPath(current_node);
            return;
        }
    }
}