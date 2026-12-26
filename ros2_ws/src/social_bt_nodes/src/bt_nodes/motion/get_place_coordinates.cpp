#include "social_bt_nodes/bt_nodes/motion/get_place_coordinates.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <sstream>
#include <string>

#include "social_bt_nodes/bt_nodes/support/package_path.hpp"
#include "yaml-cpp/yaml.h"

namespace social_bt_nodes
{
namespace
{

void replaceAll(std::string & value, const std::string & from, const std::string & to)
{
  std::size_t pos = 0;
  while ((pos = value.find(from, pos)) != std::string::npos) {
    value.replace(pos, from.length(), to);
    pos += to.length();
  }
}

std::string removeSpanishAccents(std::string value)
{
  replaceAll(value, "á", "a");
  replaceAll(value, "é", "e");
  replaceAll(value, "í", "i");
  replaceAll(value, "ó", "o");
  replaceAll(value, "ú", "u");
  replaceAll(value, "ü", "u");
  replaceAll(value, "Á", "a");
  replaceAll(value, "É", "e");
  replaceAll(value, "Í", "i");
  replaceAll(value, "Ó", "o");
  replaceAll(value, "Ú", "u");
  replaceAll(value, "Ü", "u");
  return value;
}

std::string normalizePlaceName(std::string value)
{
  value = removeSpanishAccents(value);

  auto not_space = [](unsigned char c) {return !std::isspace(c);};

  value.erase(value.begin(), std::find_if(value.begin(), value.end(), not_space));
  value.erase(std::find_if(value.rbegin(), value.rend(), not_space).base(), value.end());

  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });

  return value;
}

YAML::Node findPlaceNode(const YAML::Node & root, const std::string & place)
{
  if (!root || !root.IsMap()) {
    return YAML::Node();
  }

  if (root[place]) {
    return root[place];
  }

  const auto normalized_place = normalizePlaceName(place);
  for (const auto & item : root) {
    const auto key = item.first.as<std::string>();
    if (normalizePlaceName(key) == normalized_place) {
      return item.second;
    }
  }

  return YAML::Node();
}

std::string availablePlaces(const YAML::Node & root)
{
  if (!root || !root.IsMap()) {
    return "";
  }

  std::ostringstream out;
  bool first = true;
  for (const auto & item : root) {
    if (!first) {
      out << ", ";
    }
    out << item.first.as<std::string>();
    first = false;
  }
  return out.str();
}

}  // namespace

GetPlaceCoordinates::GetPlaceCoordinates(const std::string & name, const BT::NodeConfig & conf)
: BT::SyncActionNode(name, conf)
{
}

BT::NodeStatus GetPlaceCoordinates::tick()
{
  std::string yaml_file;
  std::string place;

  if (!getInput("yaml_file", yaml_file) || yaml_file.empty()) {
    setOutput("error_msg", "GetPlaceCoordinates: missing required input 'yaml_file'");
    return BT::NodeStatus::FAILURE;
  }

  if (!getInput("place", place) || place.empty()) {
    setOutput("error_msg", "GetPlaceCoordinates: missing required input 'place'");
    return BT::NodeStatus::FAILURE;
  }

  try {
    yaml_file = packagePath(yaml_file);
    const auto path = std::filesystem::path(yaml_file);
    if (!std::filesystem::exists(path)) {
      setOutput("error_msg", "GetPlaceCoordinates: YAML file not found: " + yaml_file);
      return BT::NodeStatus::FAILURE;
    }

    const YAML::Node root = YAML::LoadFile(yaml_file);
    const YAML::Node place_node = findPlaceNode(root, place);
    if (!place_node || !place_node.IsMap()) {
      auto msg = "GetPlaceCoordinates: place '" + place + "' not found in " + yaml_file;
      const auto places = availablePlaces(root);
      if (!places.empty()) {
        msg += ". Available places: " + places;
      }
      setOutput("error_msg", msg);
      return BT::NodeStatus::FAILURE;
    }

    if (!place_node["x"] || !place_node["y"]) {
      setOutput("error_msg", "GetPlaceCoordinates: place '" + place + "' must define at least x and y");
      return BT::NodeStatus::FAILURE;
    }

    const double x = place_node["x"].as<double>();
    const double y = place_node["y"].as<double>();
    const double yaw = place_node["yaw"] ? place_node["yaw"].as<double>() : 0.0;

    setOutput("x", x);
    setOutput("y", y);
    setOutput("yaw", yaw);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
  } catch (const std::exception & e) {
    setOutput("error_msg", std::string("GetPlaceCoordinates: ") + e.what());
    return BT::NodeStatus::FAILURE;
  }
}

}  // namespace social_bt_nodes
