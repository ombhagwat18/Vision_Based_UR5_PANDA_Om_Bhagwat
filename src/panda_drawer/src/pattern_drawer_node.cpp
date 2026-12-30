// Execute the pen motion, then render the requested outline in Gazebo.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/entity.pb.h>
#include <ignition/msgs/entity_factory.pb.h>
#include <ignition/transport/Node.hh>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/robot_trajectory/robot_trajectory.h"
#include "moveit/trajectory_processing/iterative_time_parameterization.h"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "panda_drawer/pattern_generator.hpp"
#include "pattern_interfaces/msg/draw_status.hpp"
#include "pattern_interfaces/msg/pattern_request.hpp"
#include "rclcpp/rclcpp.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

using namespace std::chrono_literals;
using pattern_interfaces::msg::DrawStatus;
using pattern_interfaces::msg::PatternRequest;
using MoveItCode = moveit::core::MoveItErrorCode;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr unsigned int kGzTimeoutMs = 5000;
using Vec3 = std::array<double, 3>;
}  // namespace

class PatternDrawer
{
public:
  explicit PatternDrawer(const rclcpp::Node::SharedPtr & node)
  : node_(node), logger_(node->get_logger()) {}

  bool initialize()
  {
    loadParameters();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    status_pub_ = node_->create_publisher<DrawStatus>("/draw_status", 10);
    marker_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      "drawing_path_marker", rclcpp::QoS(1).transient_local());
    scene_client_ = node_->create_client<moveit_msgs::srv::ApplyPlanningScene>("apply_planning_scene");

    RCLCPP_INFO(logger_, "waiting for TF frames '%s' and '%s' ...", base_frame_.c_str(), table_frame_.c_str());
    if (!waitForTransform(base_frame_, table_frame_, 120.0)) {
      RCLCPP_ERROR(logger_, "TF %s <- %s never became available", base_frame_.c_str(), table_frame_.c_str());
      return false;
    }

    // MoveGroupInterface (Humble) does not use the node namespace for the move_group actions and services,
    // so pass it explicitly: /panda/move_action, /panda/compute_cartesian_path, ...
    moveit::planning_interface::MoveGroupInterface::Options mgi_options(
      group_name_, "robot_description", node_->get_namespace());
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, mgi_options);
    // The first goal sent right after the action clients are created can lose its response
    // ("Failed to send goal response"), and MoveGroupInterface would then wait forever. A short pause lets
    // DDS discovery finish first.
    std::this_thread::sleep_for(3s);
    move_group_->setEndEffectorLink(tip_link_);
    move_group_->setPoseReferenceFrame(base_frame_);
    move_group_->setPlanningTime(5.0);
    move_group_->setNumPlanningAttempts(5);
    move_group_->setMaxVelocityScalingFactor(velocity_scale_);
    move_group_->setMaxAccelerationScalingFactor(acceleration_scale_);
    move_group_->setGoalPositionTolerance(0.002);
    move_group_->setGoalOrientationTolerance(0.02);
    RCLCPP_INFO(logger_, "MoveGroupInterface ready: group=%s tip=%s frame=%s",
      group_name_.c_str(), tip_link_.c_str(), base_frame_.c_str());

    if (!addTableToPlanningScene()) {
      RCLCPP_WARN(logger_, "table collision object was NOT added; drawing continues without it");
    }
    if (!goReady()) {
      RCLCPP_ERROR(logger_, "could not reach the 'ready' pose at start-up");
      return false;
    }

    // Subscribe last: other nodes use the subscription as the "drawer is ready" signal.
    request_sub_ = node_->create_subscription<PatternRequest>(
      "/pattern_request", 10, [this](PatternRequest::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!queue_.empty()) {
          RCLCPP_WARN(logger_, "drawer busy, queueing round %u", msg->round_id);
        }
        queue_.push_back(*msg);
        cv_.notify_one();
      });
    RCLCPP_INFO(logger_, "pattern_drawer ready, listening on /pattern_request (trace world '%s')",
      gz_world_.c_str());
    return true;
  }

  void run()
  {
    while (rclcpp::ok()) {
      PatternRequest req;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, 200ms, [this] {return !queue_.empty();});
        if (queue_.empty()) {
          continue;
        }
        req = queue_.front();
        queue_.pop_front();
      }
      std::string message;
      const auto start = std::chrono::steady_clock::now();
      bool ok = false;
      try {
        ok = draw(req, message);
      } catch (const std::exception & e) {
        message = std::string("exception: ") + e.what();
      }
      const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      if (ok) {
        RCLCPP_INFO(logger_, "round %u: %s drawn in %.1f s (%s)", req.round_id, req.label.c_str(), secs,
          message.c_str());
      } else {
        RCLCPP_ERROR(logger_, "round %u: drawing failed: %s", req.round_id, message.c_str());
      }
      DrawStatus status;
      status.round_id = req.round_id;
      status.success = ok;
      status.message = message;
      status_pub_->publish(status);
    }
  }

private:
  // Parameters
  void loadParameters()
  {
    node_->get_parameter_or("group_name", group_name_, std::string("panda_arm"));
    node_->get_parameter_or("tip_link", tip_link_, std::string("panda_pen_tip"));
    node_->get_parameter_or("base_frame", base_frame_, std::string("panda_link0"));
    node_->get_parameter_or("table_frame", table_frame_, std::string("table"));
    node_->get_parameter_or("world_frame", world_frame_, std::string("world"));
    node_->get_parameter_or("gz_world", gz_world_, std::string("dual_arm_world"));
    node_->get_parameter_or("draw_height", draw_height_, 0.012);
    node_->get_parameter_or("hover_height", hover_height_, 0.08);
    node_->get_parameter_or("point_spacing", point_spacing_, 0.008);
    node_->get_parameter_or("eef_step", eef_step_, 0.005);
    node_->get_parameter_or("min_cartesian_fraction", min_fraction_, 0.95);
    node_->get_parameter_or("attempts", attempts_, 3);
    node_->get_parameter_or("velocity_scale", velocity_scale_, 0.3);
    node_->get_parameter_or("acceleration_scale", acceleration_scale_, 0.3);
    node_->get_parameter_or("min_size", min_size_, 0.05);
    node_->get_parameter_or("max_size", max_size_, 0.18);
    node_->get_parameter_or("max_center_offset", max_center_offset_, 0.06);
    node_->get_parameter_or("trace_enabled", trace_enabled_, true);
    node_->get_parameter_or("trace_disc_radius", disc_radius_, 0.005);
    node_->get_parameter_or("table_size", table_size_, std::vector<double>{1.0, 1.2, 0.4});
    node_->get_parameter_or(
      "table_center_in_table_frame", table_center_, std::vector<double>{-0.05, 0.0, -0.2});
    node_->get_parameter_or("table_clearance", table_clearance_, 0.01);
    if (table_size_.size() != 3 || table_center_.size() != 3) {
      RCLCPP_WARN(logger_, "table_size / table_center_in_table_frame need 3 values; using defaults");
      table_size_ = {1.0, 1.2, 0.4};
      table_center_ = {-0.05, 0.0, -0.2};
    }
    RCLCPP_INFO(logger_,
      "parameters: draw_height=%.3f m hover_height=%.3f m spacing=%.3f m eef_step=%.3f m attempts=%d",
      draw_height_, hover_height_, point_spacing_, eef_step_, attempts_);
  }

  // TF helpers
  bool waitForTransform(const std::string & target, const std::string & source, double timeout_s)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
      if (tf_buffer_->canTransform(target, source, tf2::TimePointZero)) {
        return true;
      }
      std::this_thread::sleep_for(500ms);
    }
    return false;
  }

  /// Position of the `source` frame origin expressed in `target`. Frames are assumed to be axis-aligned
  /// (only translated), which holds for this cell: world, table and both robot bases share orientation.
  bool lookupTranslation(const std::string & target, const std::string & source, Vec3 & out)
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
      out = {tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z};
      const auto & q = tf.transform.rotation;
      if (std::abs(q.w) < 0.999) {
        RCLCPP_WARN_ONCE(logger_, "frame %s is rotated w.r.t. %s; only the translation is used",
          source.c_str(), target.c_str());
      }
      return true;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger_, "TF lookup %s <- %s failed: %s", target.c_str(), source.c_str(), e.what());
      return false;
    }
  }

  // Planning scene
  bool addTableToPlanningScene()
  {
    Vec3 table_in_base;
    if (!lookupTranslation(base_frame_, table_frame_, table_in_base)) {
      return false;
    }
    moveit_msgs::msg::CollisionObject obj;
    obj.header.frame_id = base_frame_;
    obj.id = "table";
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {table_size_[0], table_size_[1], table_size_[2]};
    obj.primitives.push_back(box);
    geometry_msgs::msg::Pose pose;
    pose.position.x = table_in_base[0] + table_center_[0];
    pose.position.y = table_in_base[1] + table_center_[1];
    pose.position.z = table_in_base[2] + table_center_[2] - table_clearance_;
    pose.orientation.w = 1.0;
    obj.primitive_poses.push_back(pose);
    obj.operation = moveit_msgs::msg::CollisionObject::ADD;

    if (!scene_client_->wait_for_service(60s)) {
      RCLCPP_ERROR(logger_, "apply_planning_scene service not available (is move_group running?)");
      return false;
    }
    auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    request->scene.is_diff = true;
    request->scene.world.collision_objects.push_back(obj);
    auto future = scene_client_->async_send_request(request);
    if (future.wait_for(10s) != std::future_status::ready || !future.get()->success) {
      RCLCPP_ERROR(logger_, "apply_planning_scene failed");
      return false;
    }
    RCLCPP_INFO(logger_, "table added to the planning scene (top surface %.3f m below the drawing plane)",
      table_clearance_);
    return true;
  }

  // Motion helpers
  geometry_msgs::msg::Pose makePose(double x, double y, double z) const
  {
    geometry_msgs::msg::Pose p;
    p.position.x = x;
    p.position.y = y;
    p.position.z = z;
    p.orientation.x = 1.0;   // 180 deg about x: the pen points straight down
    p.orientation.y = 0.0;
    p.orientation.z = 0.0;
    p.orientation.w = 0.0;
    return p;
  }

  bool goReady()
  {
    for (int attempt = 1; attempt <= attempts_; ++attempt) {
      move_group_->setStartStateToCurrentState();
      move_group_->setNamedTarget("ready");
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      if (move_group_->plan(plan) == MoveItCode::SUCCESS && move_group_->execute(plan) == MoveItCode::SUCCESS) {
        return true;
      }
      RCLCPP_WARN(logger_, "move to 'ready' failed (attempt %d/%d)", attempt, attempts_);
    }
    return false;
  }

  bool moveToPose(const geometry_msgs::msg::Pose & pose)
  {
    for (int attempt = 1; attempt <= attempts_; ++attempt) {
      move_group_->setStartStateToCurrentState();
      move_group_->setPoseTarget(pose, tip_link_);
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      if (move_group_->plan(plan) == MoveItCode::SUCCESS && !plan.trajectory_.joint_trajectory.points.empty()) {
        RCLCPP_INFO(logger_, "planning success: %zu trajectory points, %.2f s",
          plan.trajectory_.joint_trajectory.points.size(),
          rclcpp::Duration(plan.trajectory_.joint_trajectory.points.back().time_from_start).seconds());
        if (move_group_->execute(plan) == MoveItCode::SUCCESS) {
          return true;
        }
        RCLCPP_WARN(logger_, "execution of the approach motion failed (attempt %d/%d)", attempt, attempts_);
      } else {
        RCLCPP_WARN(logger_, "approach planning failed (attempt %d/%d)", attempt, attempts_);
      }
    }
    return false;
  }

  /// Cartesian paths come back without reliable timing, so re-time them with iterative parabolic smoothing.
  bool retime(moveit_msgs::msg::RobotTrajectory & trajectory)
  {
    auto state = move_group_->getCurrentState(2.0);
    if (!state) {
      RCLCPP_ERROR(logger_, "no current robot state for time parameterization");
      return false;
    }
    robot_trajectory::RobotTrajectory rt(move_group_->getRobotModel(), group_name_);
    rt.setRobotTrajectoryMsg(*state, trajectory);
    trajectory_processing::IterativeParabolicTimeParameterization iptp;
    if (!iptp.computeTimeStamps(rt, velocity_scale_, acceleration_scale_)) {
      return false;
    }
    rt.getRobotTrajectoryMsg(trajectory);
    return true;
  }

  // Gazebo trace (Gazebo Transport services)
  void clearTrace()
  {
    if (last_trace_.empty()) {
      return;
    }
    ignition::msgs::Entity req;
    req.set_name(last_trace_);
    req.set_type(ignition::msgs::Entity::MODEL);
    ignition::msgs::Boolean rep;
    bool result = false;
    const std::string service = "/world/" + gz_world_ + "/remove";
    if (gz_node_.Request(service, req, kGzTimeoutMs, rep, result) && result && rep.data()) {
      RCLCPP_INFO(logger_, "removed previous trace '%s'", last_trace_.c_str());
    } else {
      RCLCPP_WARN(logger_, "could not remove trace '%s' via %s", last_trace_.c_str(), service.c_str());
    }
    last_trace_.clear();
  }

  bool spawnTrace(const std::string & name, const std::vector<Vec3> & world_points)
  {
    std::ostringstream sdf;
    sdf << std::fixed << std::setprecision(5);
    sdf << "<?xml version='1.0'?><sdf version='1.8'><model name='" << name << "'><static>true</static>"
        << "<link name='link'>";
    int i = 0;
    for (const auto & p : world_points) {
      sdf << "<visual name='d" << i++ << "'><pose>" << p[0] << " " << p[1] << " " << p[2] << " 0 0 0</pose>"
          << "<cast_shadows>false</cast_shadows>"
          << "<geometry><cylinder><radius>" << disc_radius_ << "</radius><length>0.001</length></cylinder>"
          << "</geometry><material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse>"
          << "<emissive>1 0 0 1</emissive></material></visual>";
    }
    sdf << "</link></model></sdf>";

    ignition::msgs::EntityFactory req;
    req.set_sdf(sdf.str());
    req.set_name(name);
    req.set_allow_renaming(false);
    ignition::msgs::Boolean rep;
    bool result = false;
    const std::string service = "/world/" + gz_world_ + "/create";
    if (!gz_node_.Request(service, req, kGzTimeoutMs, rep, result)) {
      RCLCPP_ERROR(logger_, "Gazebo service %s timed out (is the world named '%s'?)", service.c_str(),
        gz_world_.c_str());
      return false;
    }
    if (!result || !rep.data()) {
      RCLCPP_ERROR(logger_, "Gazebo refused to create the trace '%s'", name.c_str());
      return false;
    }
    last_trace_ = name;
    RCLCPP_INFO(logger_, "trace '%s' spawned with %zu discs", name.c_str(), world_points.size());
    return true;
  }

  void publishPathMarker(const std::vector<Vec3> & base_points)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = base_frame_;
    m.header.stamp = node_->now();
    m.ns = "panda_drawing_path";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.004;
    m.color.r = 0.1f;
    m.color.g = 0.6f;
    m.color.b = 1.0f;
    m.color.a = 1.0f;
    for (const auto & p : base_points) {
      geometry_msgs::msg::Point pt;
      pt.x = p[0];
      pt.y = p[1];
      pt.z = p[2];
      m.points.push_back(pt);
    }
    marker_pub_->publish(m);
  }

  // One drawing request
  bool draw(const PatternRequest & req, std::string & message)
  {
    const std::string label = panda_drawer::toUpper(req.label);
    if (!panda_drawer::isSupportedPattern(label)) {
      message = "unsupported pattern '" + req.label + "'";
      return false;
    }
    double size = req.size;
    if (size < min_size_ || size > max_size_) {
      size = std::clamp(size, min_size_, max_size_);
      RCLCPP_WARN(logger_, "round %u: size %.3f m outside [%.2f, %.2f], clamped to %.3f m",
        req.round_id, req.size, min_size_, max_size_, size);
    }
    if (std::abs(req.center_x) > max_center_offset_ || std::abs(req.center_y) > max_center_offset_) {
      message = "pattern centre is outside the reachable drawing area";
      return false;
    }

    Vec3 table_in_base, table_in_world;
    if (!lookupTranslation(base_frame_, table_frame_, table_in_base) ||
      !lookupTranslation(world_frame_, table_frame_, table_in_world))
    {
      message = "TF lookup failed";
      return false;
    }

    RCLCPP_INFO(logger_, "round %u: drawing %s size=%.3f centre=(%.3f, %.3f) rotation=%.0f deg",
      req.round_id, label.c_str(), size, req.center_x, req.center_y, req.rotation_deg);
    clearTrace();

    const auto path2d = panda_drawer::generatePath(label, size, req.rotation_deg * kPi / 180.0, point_spacing_);
    std::vector<Vec3> base_points, world_points;
    for (const auto & p : path2d) {
      const double tx = req.center_x + p.x;
      const double ty = req.center_y + p.y;
      base_points.push_back({table_in_base[0] + tx, table_in_base[1] + ty, table_in_base[2] + draw_height_});
      // Disc centre 0.6 mm above the table: the 1 mm thick disc sits on the surface without z-fighting.
      world_points.push_back({table_in_world[0] + tx, table_in_world[1] + ty, table_in_world[2] + 0.0006});
    }
    publishPathMarker(base_points);

    std::vector<geometry_msgs::msg::Pose> waypoints;
    for (const auto & p : base_points) {
      waypoints.push_back(makePose(p[0], p[1], p[2]));
    }
    const auto & first = base_points.front();
    const auto & last = base_points.back();
    const auto hover_start = makePose(first[0], first[1], table_in_base[2] + hover_height_);
    waypoints.push_back(makePose(last[0], last[1], table_in_base[2] + hover_height_));   // lift after drawing

    bool drawn = false;
    double fraction = 0.0;
    for (int attempt = 1; attempt <= attempts_ && !drawn; ++attempt) {
      if (!moveToPose(hover_start)) {
        RCLCPP_WARN(logger_, "attempt %d/%d: cannot reach the hover pose", attempt, attempts_);
        goReady();
        continue;
      }
      move_group_->setStartStateToCurrentState();
      moveit_msgs::msg::RobotTrajectory trajectory;
      fraction = move_group_->computeCartesianPath(waypoints, eef_step_, 0.0, trajectory, true);
      RCLCPP_INFO(logger_, "attempt %d/%d: Cartesian path %.1f %% (%zu waypoints, eef_step %.3f m)",
        attempt, attempts_, fraction * 100.0, waypoints.size(), eef_step_);
      if (fraction < min_fraction_) {
        RCLCPP_WARN(logger_, "path below %.0f %%, retrying from a fresh start pose", min_fraction_ * 100.0);
        goReady();
        continue;
      }
      if (!retime(trajectory)) {
        RCLCPP_WARN(logger_, "time parameterization failed, retrying");
        goReady();
        continue;
      }
      RCLCPP_INFO(logger_, "executing %zu trajectory points (%.1f s)",
        trajectory.joint_trajectory.points.size(),
        trajectory.joint_trajectory.points.empty() ? 0.0 :
        rclcpp::Duration(trajectory.joint_trajectory.points.back().time_from_start).seconds());
      if (move_group_->execute(trajectory) == MoveItCode::SUCCESS) {
        drawn = true;
      } else {
        RCLCPP_WARN(logger_, "trajectory execution failed, retrying");
        goReady();
      }
    }
    if (!drawn) {
      message = "Cartesian planning/execution failed after " + std::to_string(attempts_) + " attempts";
      goReady();
      return false;
    }

    bool trace_ok = true;
    if (trace_enabled_) {
      trace_ok = spawnTrace("trace_" + std::to_string(req.round_id), world_points);
    }
    if (!goReady()) {
      message = "pattern drawn but the arm could not return to 'ready'";
      return false;
    }
    std::ostringstream ss;
    ss << path2d.size() << " points, path " << std::fixed << std::setprecision(0) << fraction * 100.0
       << " %, trace " << (trace_enabled_ ? (trace_ok ? "spawned" : "FAILED") : "disabled");
    message = ss.str();
    return trace_ok;
  }

  // Members
  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<DrawStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Subscription<PatternRequest>::SharedPtr request_sub_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr scene_client_;
  ignition::transport::Node gz_node_;

  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<PatternRequest> queue_;
  std::string last_trace_;

  std::string group_name_, tip_link_, base_frame_, table_frame_, world_frame_, gz_world_;
  double draw_height_{0.012}, hover_height_{0.08}, point_spacing_{0.008}, eef_step_{0.005};
  double min_fraction_{0.95}, velocity_scale_{0.3}, acceleration_scale_{0.3};
  double min_size_{0.05}, max_size_{0.18}, max_center_offset_{0.06}, disc_radius_{0.005};
  double table_clearance_{0.01};
  int attempts_{3};
  bool trace_enabled_{true};
  std::vector<double> table_size_, table_center_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("pattern_drawer", options);

  // MoveGroupInterface needs the node to be spun by another thread while we block in the worker loop.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});

  int exit_code = 0;
  {
    PatternDrawer drawer(node);
    if (drawer.initialize()) {
      drawer.run();
    } else {
      RCLCPP_FATAL(node->get_logger(), "initialisation failed, shutting down");
      exit_code = 1;
    }
  }
  rclcpp::shutdown();
  spinner.join();
  return exit_code;
}
