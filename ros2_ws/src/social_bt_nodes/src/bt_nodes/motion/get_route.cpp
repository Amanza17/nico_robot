#include "social_bt_nodes/bt_nodes/motion/get_route.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <format>
#include <sstream>
#include <string>
#include <cmath>
#include <curl/curl.h>
#include <nlohmann/json.hpp>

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

size_t WriteCallback(void* contents, size_t size, size_t nmemb, std::string* output) {
    output->append((char*)contents, size * nmemb);
    return size * nmemb;
}


void imprimirGeoJSON(const nlohmann::json& j)
{
    nlohmann::json geojson;

    geojson["type"] = "Feature";
    geojson["properties"] = {
        {"distance", j["routes"][0]["distance"]},
        {"duration", j["routes"][0]["duration"]}
    };

    geojson["geometry"] = j["routes"][0]["geometry"];

    std::cout << geojson.dump(2) << std::endl;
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

std::string buildUrl(const std::string & lat_orig, const std::string & lon_orig, const std::string & lat_dest, const std::string & lon_dest )
{
    std::string beginning = "http://localhost:5001/route/v1/foot/";
    std::string ending = "?overview=full&geometries=geojson&steps=true";
    return beginning + lon_orig + "," + lat_orig + ";" + lon_dest + "," + lat_dest + ending;
}


}

// namespace

GetRoute::GetRoute(const std::string & name, const BT::NodeConfig & conf)
: BT::StatefulActionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

  gps_sub_ = node_->create_subscription<geometry_msgs::msg::Point>(
    "/gps_location",
    10,
    [this](const geometry_msgs::msg::Point::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(gps_mutex_);
      last_gps_location_ = *msg;
      has_gps_location_ = true;
    });
}

BT::NodeStatus GetRoute::onStart()
{
  setOutput("error_msg", "");
  double timeout = 10.0;
  if (!getInput("gps_timeout", timeout) || !std::isfinite(timeout) || timeout <= 0.0) {
    setOutput("error_msg", "GetRoute: invalid gps_timeout");
    RCLCPP_ERROR(node_->get_logger(), "GetRoute: invalid gps_timeout");
    return BT::NodeStatus::FAILURE;
  }
  gps_deadline_ = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(timeout));
  RCLCPP_INFO(node_->get_logger(), "GetRoute: waiting for /gps_location (%.1f s)", timeout);
  return onRunning();
}

BT::NodeStatus GetRoute::onRunning()
{
  geometry_msgs::msg::Point origin;
  bool received;
  {
    std::lock_guard<std::mutex> lock(gps_mutex_);
    received = has_gps_location_;
    origin = last_gps_location_;
  }
  if (received) {
    return requestRoute(origin);
  }
  if (std::chrono::steady_clock::now() >= gps_deadline_) {
    const std::string error = "GetRoute: timeout waiting for /gps_location (x=longitude, y=latitude)";
    setOutput("error_msg", error);
    RCLCPP_ERROR(node_->get_logger(), "%s", error.c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus GetRoute::requestRoute(const geometry_msgs::msg::Point & origin)
{
  const auto fail = [this](const std::string & error) {
    setOutput("error_msg", error);
    RCLCPP_ERROR(node_->get_logger(), "%s", error.c_str());
    return BT::NodeStatus::FAILURE;
  };
  std::string latitude_dest;
  std::string longitude_dest;

  std::string city;
  std::string url;
  std::string response;

  if (!getInput("lat", latitude_dest) || latitude_dest.empty()) {
    return fail("GetRoute: missing required input 'lat'");
  }

  if (!getInput("lon", longitude_dest) || longitude_dest.empty()) {
    return fail("GetRoute: missing required input 'lon'");
  }


  char buf_lon[50];
  char buf_lat[50];
  std::snprintf(buf_lon, sizeof(buf_lon), "%.7f", origin.x);
  std::snprintf(buf_lat, sizeof(buf_lat), "%.7f", origin.y);

  std::string lon_orig = buf_lon;
  std::string lat_orig = buf_lat;


  try {
    url = buildUrl(lat_orig, lon_orig,latitude_dest, longitude_dest);
    std::cout << url << std::endl;

    CURL* curl = curl_easy_init();
    if (!curl) {
      return fail("GetRoute: curl init failed");
    }

    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, WriteCallback);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
    curl_easy_setopt(curl, CURLOPT_USERAGENT, "robot_nico/1.0");
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 3L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 10L);
    curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);

    CURLcode res = curl_easy_perform(curl);
    curl_easy_cleanup(curl);

    if (res != CURLE_OK) {
      return fail(std::string("GetRoute: curl error: ") + curl_easy_strerror(res));
    }

    std::cout << response << std::endl;
    auto json = nlohmann::json::parse(response);
    if (json.value("code", std::string()) != "Ok") {
      return fail("GetRoute: OSRM error: " + response);
    }

    if (!json.contains("routes") || !json["routes"].is_array() || json["routes"].empty()) {
      return fail("GetRoute: no route found for '" + url + "'");
    }

    if (!json["routes"][0].contains("geometry") ||
      !json["routes"][0]["geometry"].contains("coordinates"))
    {
      return fail("GetRoute: route response does not contain geometry coordinates");
    }

    auto coordinates = json["routes"][0]["geometry"]["coordinates"];
    std::cout << "GEOJSON\n";
    imprimirGeoJSON(json);
    std::cout << "\nFINGEOJSON\n";

    // The route ends in the axis of the street: the address itself says on which side of it.
    const nlohmann::json walk = {
      {"points", coordinates}, {"door", {std::stod(longitude_dest), std::stod(latitude_dest)}}};
    setOutput("coords", walk.dump());

    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
  } catch (const std::exception & e) {
    return fail(std::string("GetRoute: ") + e.what());
  }
}

}  // namespace social_bt_nodes
