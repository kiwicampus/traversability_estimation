#include "traversability_estimation/TraversabilityEstimationComponent.hpp"

#include <rclcpp_components/register_node_macro.hpp>

namespace traversability_estimation {

TraversabilityEstimationComponent::TraversabilityEstimationComponent(const rclcpp::NodeOptions& options)
    : node_(std::make_shared<rclcpp::Node>("traversability_estimation", options)),
      traversabilityEstimation_(std::make_unique<TraversabilityEstimation>(node_)) {}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr TraversabilityEstimationComponent::get_node_base_interface()
    const {
  return node_->get_node_base_interface();
}

}  // namespace traversability_estimation

RCLCPP_COMPONENTS_REGISTER_NODE(traversability_estimation::TraversabilityEstimationComponent)
