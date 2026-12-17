#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "traversability_estimation/TraversabilityEstimation.hpp"

namespace traversability_estimation {

/*!
 * Loadable wrapper around TraversabilityEstimation, so it can share a component container (and a process) with
 * the elevation mapper it reads from. The standalone executable runs the same class.
 */
class TraversabilityEstimationComponent {
 public:
  explicit TraversabilityEstimationComponent(const rclcpp::NodeOptions& options);

  //! What rclcpp_components needs to add the node to the container's executor.
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

 private:
  //! Declared before the estimator: the estimator holds the node and is destroyed first.
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<TraversabilityEstimation> traversabilityEstimation_;
};

}  // namespace traversability_estimation
