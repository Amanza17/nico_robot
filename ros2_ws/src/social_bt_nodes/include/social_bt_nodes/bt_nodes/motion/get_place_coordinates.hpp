#ifndef SOCIAL_BT_NODES__BT_NODES__MOTION__GET_PLACE_COORDINATES_HPP_
#define SOCIAL_BT_NODES__BT_NODES__MOTION__GET_PLACE_COORDINATES_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"

namespace social_bt_nodes
{

class GetPlaceCoordinates : public BT::SyncActionNode
{
public:
  GetPlaceCoordinates(const std::string & name, const BT::NodeConfig & conf);
  GetPlaceCoordinates() = delete;
  ~GetPlaceCoordinates() override = default;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("yaml_file", "YAML file containing place coordinates"),
      BT::InputPort<std::string>("place", "Place name to search in the YAML file"),
      BT::OutputPort<double>("x", "Goal X coordinate in meters"),
      BT::OutputPort<double>("y", "Goal Y coordinate in meters"),
      BT::OutputPort<double>("yaw", "Goal yaw in radians"),
      BT::OutputPort<std::string>("error_msg", "Error message if the place cannot be resolved")
    };
  }
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__MOTION__GET_PLACE_COORDINATES_HPP_
