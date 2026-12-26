#ifndef SOCIAL_BT_NODES__BT_NODES__SUPPORT__PAUSABLE_GOAL_HPP_
#define SOCIAL_BT_NODES__BT_NODES__SUPPORT__PAUSABLE_GOAL_HPP_

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"

namespace social_bt_nodes
{

/// Follows motion_gate: missions may move only while the owner is "auto".
class MotionOwner
{
public:
  explicit MotionOwner(const rclcpp::Node::SharedPtr & node)
  : data_(std::make_shared<Data>())
  {
    owner_sub_ = node->create_subscription<std_msgs::msg::String>(
      "/nico/motion/owner", rclcpp::QoS(1).transient_local().reliable(),
      [data = data_](std_msgs::msg::String::ConstSharedPtr msg) {
        data->allowed = msg->data == "auto";
      });
    cancel_sub_ = node->create_subscription<std_msgs::msg::Empty>(
      "/nico/motion/cancel", 10,
      [data = data_](std_msgs::msg::Empty::ConstSharedPtr) {++data->cancels;});
  }
  /// True as well when no gate is running, so nodes keep working on their own.
  bool allowed() const {return data_->allowed;}
  unsigned cancels() const {return data_->cancels;}

private:
  struct Data
  {
    std::atomic<bool> allowed {true};
    std::atomic<unsigned> cancels {0};
  };
  std::shared_ptr<Data> data_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr owner_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_sub_;
};

/// Action goal that is cancelled while the robot is held and sent again afterwards.
/// Callbacks may run in another executor thread, and goals of earlier sends are ignored.
template<typename ActionT>
class PausableGoal
{
public:
  using Client = rclcpp_action::Client<ActionT>;
  using Handle = rclcpp_action::ClientGoalHandle<ActionT>;
  enum class Status {RUNNING, SUCCEEDED, FAILED, REJECTED, USER_CANCELED, TIMEOUT};

  PausableGoal(
    const rclcpp::Node::SharedPtr & node, const std::string & action_name, bool pausable = true)
  : node_(node), client_(rclcpp_action::create_client<ActionT>(node, action_name)),
    owner_(node), pausable_(pausable), shared_(std::make_shared<Shared>()) {}
  ~PausableGoal() {stop();}

  bool wait_for_server(std::chrono::duration<double> timeout)
  {
    return client_->wait_for_action_server(timeout);
  }

  void start(
    const typename ActionT::Goal & goal, double timeout,
    std::function<void(typename ActionT::Goal &)> refresh = nullptr)
  {
    stop();
    goal_ = goal;
    refresh_ = std::move(refresh);
    timeout_ = timeout;
    moving_time_ = 0.0;
    last_poll_ = node_->now();
    cancels_ = owner_.cancels();
    paused_ = false;
    if (!pausable_ || owner_.allowed()) {send();} else {paused_ = true;}
  }

  Status poll()
  {
    const auto now = node_->now();
    const double dt = std::max(0.0, (now - last_poll_).seconds());
    last_poll_ = now;
    if (owner_.cancels() != cancels_) {stop(); return Status::USER_CANCELED;}
    if (pausable_ && !owner_.allowed()) {
      if (!paused_) {
        RCLCPP_INFO(node_->get_logger(), "Motion held: goal kept to be resumed");
        stop();
        paused_ = true;
      }
      return Status::RUNNING;
    }
    if (paused_) {
      RCLCPP_INFO(node_->get_logger(), "Motion allowed: sending goal");
      paused_ = false;
      send();
      return Status::RUNNING;
    }
    moving_time_ += dt;  // waiting at a crossing does not use up the timeout
    if (moving_time_ > timeout_) {stop(); return Status::TIMEOUT;}
    std::lock_guard<std::mutex> lock(shared_->mutex);
    if (shared_->rejected) {return Status::REJECTED;}
    if (!shared_->finished) {return Status::RUNNING;}
    return shared_->succeeded ? Status::SUCCEEDED : Status::FAILED;
  }

  void stop()
  {
    typename Handle::SharedPtr handle;
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      ++shared_->generation;  // a late acceptance is cancelled in its callback
      if (!shared_->finished) {handle = shared_->handle;}
      shared_->handle.reset();
    }
    if (handle) {cancel(client_, handle);}
  }

  typename ActionT::Result::SharedPtr result() const
  {
    std::lock_guard<std::mutex> lock(shared_->mutex);
    return shared_->result;
  }

private:
  struct Shared
  {
    std::mutex mutex;
    unsigned generation {0};
    typename Handle::SharedPtr handle;
    typename ActionT::Result::SharedPtr result;
    bool rejected {false}, finished {false}, succeeded {false};
  };

  static void cancel(
    const typename Client::SharedPtr & client, const typename Handle::SharedPtr & handle)
  {
    try {client->async_cancel_goal(handle);} catch (const std::exception &) {
      // The server already finished or forgot this goal.
    }
  }

  void send()
  {
    unsigned generation;
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      generation = ++shared_->generation;
      shared_->handle.reset();
      shared_->result.reset();
      shared_->rejected = shared_->finished = shared_->succeeded = false;
    }
    if (refresh_) {refresh_(goal_);}
    typename Client::SendGoalOptions options;
    options.goal_response_callback =
      [shared = shared_, generation, weak = std::weak_ptr<Client>(client_)](
      const typename Handle::SharedPtr & handle) {
        bool stale;
        {
          std::lock_guard<std::mutex> lock(shared->mutex);
          stale = shared->generation != generation;
          if (!stale) {
            shared->rejected = !handle;
            shared->handle = handle;
          }
        }
        auto client = weak.lock();
        if (stale && handle && client) {cancel(client, handle);}
      };
    options.result_callback =
      [shared = shared_, generation](const typename Handle::WrappedResult & wrapped) {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (shared->generation != generation) {return;}
        shared->finished = true;
        shared->succeeded = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED;
        shared->result = wrapped.result;
      };
    client_->async_send_goal(goal_, options);
  }

  rclcpp::Node::SharedPtr node_;
  typename Client::SharedPtr client_;
  MotionOwner owner_;
  bool pausable_, paused_ {false};
  std::shared_ptr<Shared> shared_;
  typename ActionT::Goal goal_;
  std::function<void(typename ActionT::Goal &)> refresh_;
  double timeout_ {0.0}, moving_time_ {0.0};
  rclcpp::Time last_poll_;
  unsigned cancels_ {0};
};

}  // namespace social_bt_nodes
#endif  // SOCIAL_BT_NODES__BT_NODES__SUPPORT__PAUSABLE_GOAL_HPP_
