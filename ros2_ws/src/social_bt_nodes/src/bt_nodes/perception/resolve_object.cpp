#include "social_bt_nodes/bt_nodes/perception/resolve_object.hpp"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <utility>
#include <vector>

#include "social_bt_nodes/bt_nodes/support/package_path.hpp"
#include "yaml-cpp/yaml.h"

namespace social_bt_nodes
{
namespace
{
/// Lower case, no accents or punctuation, no leading articles or prepositions.
std::string normalize(std::string text)
{
  const std::vector<std::pair<std::string, std::string>> accents {
    {"á", "a"}, {"é", "e"}, {"í", "i"}, {"ó", "o"}, {"ú", "u"}, {"ü", "u"},
    {"Á", "a"}, {"É", "e"}, {"Í", "i"}, {"Ó", "o"}, {"Ú", "u"}, {"Ñ", "ñ"}};
  for (const auto & [from, to] : accents) {
    for (size_t at = 0; (at = text.find(from, at)) != std::string::npos; at += to.size()) {
      text.replace(at, from.size(), to);
    }
  }
  std::string clean;
  for (const unsigned char c : text) {
    clean += c < 128 ? (std::isalnum(c) ? static_cast<char>(std::tolower(c)) : ' ') :
      static_cast<char>(c);
  }
  static const std::vector<std::string> skip {
    "a", "al", "hasta", "el", "la", "los", "las", "un", "una", "unos", "unas", "mi", "alguna",
    "algun"};
  std::istringstream words(clean);
  std::string word, result;
  while (words >> word) {
    if (result.empty() && std::find(skip.begin(), skip.end(), word) != skip.end()) {continue;}
    result += (result.empty() ? "" : " ") + word;
  }
  return result;
}
}  // namespace

ResolveObject::ResolveObject(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode(name, config) {}

BT::NodeStatus ResolveObject::tick()
{
  std::string spoken, path;
  if (!getInput("object", spoken) || !getInput("yaml_file", path)) {return BT::NodeStatus::FAILURE;}
  try {
    path = packagePath(path);
    const auto wanted = normalize(spoken);
    for (const auto & entry : YAML::LoadFile(path)) {
      const auto label = entry.first.as<std::string>();
      bool found = normalize(label) == wanted;
      for (const auto & synonym : entry.second) {
        found |= normalize(synonym.as<std::string>()) == wanted;
      }
      if (found) {
        setOutput("label", label);
        return BT::NodeStatus::SUCCESS;
      }
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("ResolveObject"), "%s", error.what());
  }
  return BT::NodeStatus::FAILURE;
}
}  // namespace social_bt_nodes
