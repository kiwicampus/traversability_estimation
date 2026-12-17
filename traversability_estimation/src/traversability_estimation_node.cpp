/*
 * traversability_estimation_node.cpp
 *
 *  Created on: Oct 22, 2014
 *      Author: Ralf Kaestner, Peter Fankhauser
 *   Institute: ETH Zurich, Autonomous Systems Lab
 *
 *  PORTED TO ROS2 HUMBLE BY : Muhammad Ahmed
 */

#include "rclcpp/rclcpp.hpp"
#include "traversability_estimation/TraversabilityEstimationComponent.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  {
    traversability_estimation::TraversabilityEstimationComponent traversabilityEstimation{rclcpp::NodeOptions()};

    // Spin
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(traversabilityEstimation.get_node_base_interface());
    executor.spin();
  }
  rclcpp::shutdown();

  return 0;
}
