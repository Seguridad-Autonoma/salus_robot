// Receive-only. The Python arbiter remains the sole owner of output and safety policy.
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pybind11/pybind11.h>
#include <rclcpp/rclcpp.hpp>

namespace py = pybind11;
using namespace std::chrono_literals;

class Runtime {
 public:
  Runtime() : context_(std::make_shared<rclcpp::Context>()) {
    context_->init(0, nullptr);
  }
  ~Runtime() { context_->shutdown("dispatch complete"); }
  rclcpp::Context::SharedPtr context_;
};

class Dispatcher {
 public:
  Dispatcher(std::shared_ptr<Runtime> runtime, const std::string & name)
      : runtime_(std::move(runtime)),
        node_("salus_dispatch_" + name, rclcpp::NodeOptions().context(runtime_->context_)
                  .use_global_arguments(false).enable_rosout(false)
                  .start_parameter_services(false).start_parameter_event_publisher(false)),
        executor_(options(runtime_->context_)) {
    executor_.add_node(node_.get_node_base_interface());
  }

  void listen(const std::string & topic, const std::string & type, int depth,
              bool reliable, py::function callback) {
    if (topic.empty() || topic.front() != '/' || depth <= 0) {
      throw std::invalid_argument("only resolved topics with bounded history");
    }
    auto qos = rclcpp::QoS(depth);
    if (!reliable) qos.best_effort();
    // Keep Python references here. ROS may copy callbacks without the GIL.
    const auto index = callbacks_.size();
    callbacks_.push_back(std::move(callback));
    subscriptions_.push_back(node_.create_generic_subscription(
        topic, type, qos, [this, index](std::shared_ptr<rclcpp::SerializedMessage> msg) {
          const auto & data = msg->get_rcl_serialized_message();
          py::gil_scoped_acquire guard;
          callbacks_.at(index)(py::bytes(
              reinterpret_cast<const char *>(data.buffer), data.buffer_length));
        }));
  }

  // Humble generic subscriptions discard MessageInfo. Only safe velocity
  // needs the DDS publication time, so keep the other inputs serialized.
  void safe_velocity(const std::string & topic, py::function callback) {
    using Twist = geometry_msgs::msg::Twist;
    const auto index = callbacks_.size();
    callbacks_.push_back(std::move(callback));
    subscriptions_.push_back(node_.create_subscription<Twist>(
        topic, rclcpp::QoS(10), [this, index](Twist::ConstSharedPtr msg,
                                              const rclcpp::MessageInfo & info) {
          py::gil_scoped_acquire guard;
          callbacks_.at(index)(msg->linear.x, msg->linear.y, msg->linear.z,
                               msg->angular.x, msg->angular.y, msg->angular.z,
                               info.get_rmw_message_info().source_timestamp);
        }));
  }

  void odometry(const std::string & topic, py::function callback) {
    const auto index = callbacks_.size();
    callbacks_.push_back(std::move(callback));
    subscriptions_.push_back(node_.create_subscription<nav_msgs::msg::Odometry>(
        topic, rclcpp::QoS(1), [this, index](const rclcpp::SerializedMessage & msg,
                                             const rclcpp::MessageInfo & info) {
          // Entry after DDS take, before acquiring the GIL or decoding in Python.
          const auto entry = std::chrono::system_clock::now().time_since_epoch();
          const auto & data = msg.get_rcl_serialized_message();
          py::gil_scoped_acquire guard;
          callbacks_.at(index)(py::bytes(
              reinterpret_cast<const char *>(data.buffer), data.buffer_length),
              info.get_rmw_message_info().source_timestamp,
              std::chrono::duration_cast<std::chrono::nanoseconds>(entry).count());
        }));
  }

  void watchdog(py::function callback) {
    if (timer_) throw std::logic_error("watchdog already installed");
    tick_ = std::move(callback);
    timer_ = node_.create_wall_timer(20ms, [this]() {
      py::gil_scoped_acquire guard;
      tick_();
    });
  }

  void next() {
    py::gil_scoped_release release;
    executor_.spin_once(100ms);  // bounded idle shutdown, wakes on DDS or timer
  }

 private:
  static rclcpp::ExecutorOptions options(const rclcpp::Context::SharedPtr & context) {
    rclcpp::ExecutorOptions opts;
    opts.context = context;
    return opts;
  }

  std::shared_ptr<Runtime> runtime_;
  std::vector<py::function> callbacks_;
  py::function tick_;
  rclcpp::Node node_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

PYBIND11_MODULE(_salus_nav_dispatch, module) {
  py::class_<Runtime, std::shared_ptr<Runtime>>(module, "Runtime").def(py::init<>());
  py::class_<Dispatcher>(module, "Dispatcher")
      .def(py::init<std::shared_ptr<Runtime>, const std::string &>())
      .def("listen", &Dispatcher::listen)
      .def("safe_velocity", &Dispatcher::safe_velocity)
      .def("odometry", &Dispatcher::odometry)
      .def("watchdog", &Dispatcher::watchdog)
      .def("next", &Dispatcher::next);
}
