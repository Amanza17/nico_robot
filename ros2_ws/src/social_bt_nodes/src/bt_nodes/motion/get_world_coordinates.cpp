#include "social_bt_nodes/bt_nodes/motion/get_world_coordinates.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <curl/curl.h>
#include <nlohmann/json.hpp>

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

size_t WriteCallback(void* contents, size_t size, size_t nmemb, std::string* output) {
    output->append((char*)contents, size * nmemb);
    return size * nmemb;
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

std::string normalizePlaceNameForUrl(std::string value)
{
    value = removeSpanishAccents(value);

    std::transform(value.begin(), value.end(), value.begin(),
        [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });

    std::istringstream iss(value);

    std::string word;
    std::string result;

    while (iss >> word)
    {
        if (!result.empty())
            result += '+';

        result += word;
    }

    return result;
}

std::string escape(const std::string & text)
{
  static const char * digits = "0123456789ABCDEF";
  std::string result;
  for (const unsigned char c : text) {
    if (std::isalnum(c) || c == '+' || c == '-' || c == '.' || c == '_') {
      result += static_cast<char>(c);
    } else {  // commas, and the two bytes of an ñ
      result += {'%', digits[c >> 4], digits[c & 15]};
    }
  }
  return result;
}

std::string buildUrl(const std::string & received, const std::string & options)
{
  return "https://nominatim.openstreetmap.org/search?q=" + escape(normalizePlaceNameForUrl(received)) +
         "&format=jsonv2" + options;
}

/// Results of Nominatim. Throws if it does not answer.
nlohmann::json search(const std::string & url)
{
  std::string response;
  CURL * curl = curl_easy_init();
  if (!curl) {throw std::runtime_error("curl init failed");}
  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, WriteCallback);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
  curl_easy_setopt(curl, CURLOPT_USERAGENT, "robot_nico/1.0");
  curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 3L);
  curl_easy_setopt(curl, CURLOPT_TIMEOUT, 10L);
  curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
  const CURLcode res = curl_easy_perform(curl);
  curl_easy_cleanup(curl);
  if (res != CURLE_OK) {throw std::runtime_error(std::string("curl error: ") + curl_easy_strerror(res));}
  auto json = nlohmann::json::parse(response);
  return json.is_array() ? json : nlohmann::json::array();
}

}  // namespace

GetWorldCoordinates::GetWorldCoordinates(const std::string & name, const BT::NodeConfig & conf)
: BT::SyncActionNode(name, conf)
{
  rclcpp::Node::SharedPtr node;
  if (config().blackboard && config().blackboard->get("node", node) && node) {
    gps_sub_ = node->create_subscription<geometry_msgs::msg::Point>(
      "/gps_location", 10, [this](const geometry_msgs::msg::Point::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(gps_mutex_);
        gps_ = *msg;
      });
  }
}

BT::NodeStatus GetWorldCoordinates::tick()
{
  std::string place, city;
  if (!getInput("place", place) || place.empty()) {
    setOutput("error_msg", "GetWorldCoordinates: missing required input 'place'");
    return BT::NodeStatus::FAILURE;
  }
  if (!getInput("city", city)) {
    city = "Soria";
  }
  double near = 1500.0;
  std::ignore = getInput("near", near);
  std::optional<geometry_msgs::msg::Point> gps;
  {
    std::lock_guard<std::mutex> lock(gps_mutex_);
    gps = gps_;
  }

  try {
    nlohmann::json found = nlohmann::json::array();
    if (gps && near > 0.0) {
      // "farmacia" means the nearest one, not any in the city.
      const double dy = near / 111320.0, dx = dy / std::cos(gps->y * M_PI / 180.0);
      std::ostringstream options;
      options << std::fixed << std::setprecision(6) << "&limit=20&bounded=1&viewbox=" << gps->x - dx << ","
              << gps->y - dy << "," << gps->x + dx << "," << gps->y + dy;
      found = search(buildUrl(place, options.str()));
      const auto distance = [&](const nlohmann::json & item) {
          const double x = std::stod(item["lon"].get<std::string>()) - gps->x;
          const double y = std::stod(item["lat"].get<std::string>()) - gps->y;
          return std::hypot(x * dy / dx, y);
        };
      std::sort(found.begin(), found.end(), [&](const auto & a, const auto & b) {
          return distance(a) < distance(b);
        });
    }
    const std::string query = city.empty() ? place : place + ", " + city;
    if (found.empty()) {
      found = search(buildUrl(query, "&limit=1"));
    }
    if (found.empty()) {
      setOutput("error_msg", "GetWorldCoordinates: place '" + query + "' was not found");
      return BT::NodeStatus::FAILURE;
    }
    const auto & best = found[0];
    setOutput("lat", best["lat"].get<std::string>());
    setOutput("lon", best["lon"].get<std::string>());
    // Spoken aloud: name, number and street are enough. Reading the province takes ten seconds.
    std::string name = best["display_name"].get<std::string>();
    std::size_t end = 0;
    for (int part = 0; part < 3 && end != std::string::npos; ++part) {
      end = name.find(',', part ? end + 1 : 0);
    }
    setOutput("full_name", name.substr(0, end));
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
  } catch (const std::exception & e) {
    setOutput("error_msg", std::string("GetWorldCoordinates: ") + e.what());
    return BT::NodeStatus::FAILURE;
  }
}

}  // namespace social_bt_nodes
