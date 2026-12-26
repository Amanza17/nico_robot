#ifndef SOCIAL_BT_NODES__BT_NODES__SUPPORT__PACKAGE_PATH_HPP_
#define SOCIAL_BT_NODES__BT_NODES__SUPPORT__PACKAGE_PATH_HPP_

#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace social_bt_nodes
{
/// "package://robot_nico/config/places.yaml" -> its real path. Any other path is returned as it is.
inline std::string packagePath(const std::string & path)
{
  const std::string scheme = "package://";
  if (path.rfind(scheme, 0) != 0) {return path;}
  const auto rest = path.substr(scheme.size());
  const auto slash = rest.find('/');
  if (slash == std::string::npos) {
    return ament_index_cpp::get_package_share_directory(rest);
  }
  return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) + rest.substr(slash);
}
}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__SUPPORT__PACKAGE_PATH_HPP_
