#ifndef SOCIAL_BT_NODES__BT_NODES__PERCEPTION__RESOLVE_OBJECT_HPP_
#define SOCIAL_BT_NODES__BT_NODES__PERCEPTION__RESOLVE_OBJECT_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"

namespace social_bt_nodes
{
/// Spoken Spanish name -> detector class. FAILURE means it is a place, not a known object.
class ResolveObject : public BT::SyncActionNode
{
public:
  ResolveObject(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("object", "Name as spoken"),
      BT::InputPort<std::string>("yaml_file", "Absolute path, or package://PKG/path"),
      BT::OutputPort<std::string>("label", "Detector class")};
  }
  BT::NodeStatus tick() override;
};
}  // namespace social_bt_nodes
#endif  // SOCIAL_BT_NODES__BT_NODES__PERCEPTION__RESOLVE_OBJECT_HPP_
