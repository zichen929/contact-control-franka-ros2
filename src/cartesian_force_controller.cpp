#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <franka_msgs/msg/franka_robot_state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/qos.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "fr3_contact_controller/cartesian_hybrid_controller.hpp"
#include "fr3_contact_controller/cartesian_hybrid_iac1_controller.hpp"

namespace fr3_contact_controller
{
namespace
{
using Joints = std::array<double, 7>;
using Telemetry = std_msgs::msg::Float64MultiArray;
constexpr std::size_t joint2 = 1;
constexpr std::size_t joint4 = 3;
constexpr std::size_t joint5 = 4;
constexpr std::size_t joint6 = 5;
constexpr Joints hold_kp{600, 120, 600, 120, 250, 150, 50};
constexpr Joints hold_kd{50, 12, 50, 12, 30, 25, 15};
constexpr Joints effort_limit{12, 12, 12, 12, 5, 5, 5};
constexpr double tare_duration = 0.25;
constexpr double tare_timeout = 2.0;
constexpr double stationary_speed = 0.02;
constexpr double pose_tolerance = 0.02;
constexpr double transition_duration = 0.15;
constexpr double no_contact_travel = 0.01;
constexpr double max_tool_travel = 0.02;

constexpr std::pair<const char *, double HybridContact::*> hybrid_parameters[]{
  {"x_offset_m", &HybridContact::x_offset},
  {"x_motion_s", &HybridContact::motion_seconds},
  {"x_final_hold_s", &HybridContact::hold_seconds},
  {"x_kp", &HybridContact::kp},
  {"x_kd", &HybridContact::kd},
  {"x_ki", &HybridContact::ki},
  {"x_max_acceleration", &HybridContact::max_acceleration},
  {"x_max_error_m", &HybridContact::max_error},
  {"x_max_speed_m_s", &HybridContact::max_speed},
  {"x_integral_limit_m_s2", &HybridContact::integral_limit},
  {"min_xz_singular_value_m_rad", &HybridContact::min_singular_value},
  {"jacobian_filter_time_s", &HybridContact::jacobian_filter_time},
  {"active_excursion_rad", &HybridContact::joint2_excursion},
  {"joint_4_excursion_rad", &HybridContact::joint4_excursion},
};

constexpr std::pair<const char *, double Iac1Tracking::*> iac1_parameters[]{
  {"x_offset_m", &Iac1Tracking::x_offset},
  {"z_offset_m", &Iac1Tracking::z_offset},
  {"nominal_angle_rad", &Iac1Tracking::nominal_angle},
  {"initial_effective_angle_rad", &Iac1Tracking::initial_angle},
  {"max_angle_offset_rad", &Iac1Tracking::max_angle_offset},
  {"adaptation_gamma", &Iac1Tracking::gamma},
  {"motion_kp", &Iac1Tracking::kp},
  {"motion_kv", &Iac1Tracking::kv},
  {"max_motion_acceleration_m_s2", &Iac1Tracking::max_acceleration},
  {"model_difference_step_s", &Iac1Tracking::difference_step},
  {"min_xz_singular_value_m_rad", &Iac1Tracking::min_singular_value},
  {"max_x_speed_m_s", &Iac1Tracking::max_x_speed},
  {"max_target_offset_m", &Iac1Tracking::max_target_offset},
  {"max_task_wrench_N", &Iac1Tracking::max_wrench},
  {"trajectory_duration_s", &Iac1Tracking::trajectory_seconds},
  {"run_duration_s", &Iac1Tracking::run_seconds},
  {"active_excursion_rad", &Iac1Tracking::joint_excursion},
};

enum class Phase {
  taring = 0, seeking_contact, force_control, complete, invalid_state, force_limit,
  workspace_limit, joint_limit, jacobian_limit, no_contact, contact_lost, speed_limit,
  tare_timeout = 14, x_tracking_limit, x_speed_limit, angle_limit, acceleration_limit, wrench_limit
};

bool terminal_phase(Phase phase)
{
  return (phase >= Phase::complete && phase <= Phase::speed_limit) ||
         phase >= Phase::tare_timeout;
}

double smooth_step(double fraction)
{
  const double s = std::clamp(fraction, 0.0, 1.0);
  return s * s * (3.0 - 2.0 * s);
}

bool active_joint(std::size_t i)
{
  return i == joint2 || i == joint4;
}

template<typename Pose>
pinocchio::SE3 read_transform(const Pose & pose)
{
  if (pose.size() != 7 || !std::all_of(pose.begin(), pose.end(),
    [](double value) {return std::isfinite(value);}))
  {
    throw std::invalid_argument("Expected a finite [x, y, z, qx, qy, qz, qw] transform");
  }
  const Eigen::Quaterniond rotation(pose[6], pose[3], pose[4], pose[5]);
  if (std::abs(rotation.norm() - 1.0) > 1e-3) {
    throw std::invalid_argument("Transform quaternion must have unit norm");
  }
  return {rotation.normalized().toRotationMatrix(), Eigen::Vector3d(pose[0], pose[1], pose[2])};
}

struct RobotTransforms
{
  pinocchio::SE3 flange_to_tool{pinocchio::SE3::Identity()};
  pinocchio::SE3 tool_to_stiffness{pinocchio::SE3::Identity()};
  std::chrono::steady_clock::time_point received{};
};

struct WristReference
{
  Eigen::Vector2d position;
  Eigen::Vector2d velocity;
};

template<typename Interfaces>
std::size_t find_interface(const Interfaces & interfaces, const std::string & name)
{
  const auto found = std::find_if(interfaces.begin(), interfaces.end(),
    [&name](const auto & interface) {return interface.get_name() == name;});
  if (found == interfaces.end()) {
    throw std::invalid_argument("Missing interface " + name);
  }
  return static_cast<std::size_t>(found - interfaces.begin());
}
}  // namespace

class CartesianForceController : public controller_interface::ControllerInterface
{
  using Callback = controller_interface::CallbackReturn;
  using Result = controller_interface::return_type;
  using Configuration = controller_interface::InterfaceConfiguration;
  using State = rclcpp_lifecycle::State;

protected:
  explicit CartesianForceController(HybridContact hybrid) : hybrid_(std::move(hybrid)) {}
  explicit CartesianForceController(bool vertical) : vertical_(vertical) {}
  explicit CartesianForceController(Iac1Tracking iac1) : iac1_(std::move(iac1)) {}

public:
  CartesianForceController() = default;

  Callback on_init() override
  {
    auto_declare<std::string>("force_sensor", "fr3_tcp");
    auto_declare<std::string>("flange_frame", "fr3_link8");
    auto_declare<std::string>("robot_state_topic", "/franka_robot_state_broadcaster/robot_state");
    auto_declare<std::vector<double>>("flange_to_tool", {});
    auto_declare<std::vector<double>>("tool_to_stiffness", {});
    auto_declare<bool>("require_contact_pose", false);
    auto_declare<std::vector<double>>(
      "contact_pose", {-0.0675195, 0.396815, 0.0480358, -1.59451, -0.0303511, 2.00252, 0.828859});
    auto_declare<double>("force_target", iac1_ ? 3.0 : 2.0);
    auto_declare<double>("max_measured_force", 12.0);
    auto_declare<double>("max_vertical_speed", iac1_ ? 0.5 : 0.02);
    auto_declare<double>("force_kp", iac1_ ? 1.0 : 0.2);
    if (!iac1_) {
      auto_declare<double>("force_ki", 0.5);
    }
    if (iac1_) {
      auto_declare<bool>("vertical_wrist", false);
      auto_declare<bool>("align_wrist_until_contact", false);
      auto_declare<bool>("force_feedback_base_z", false);
      auto_declare<double>("friction_compensation_mu", 0.0);
      auto_declare<double>("friction_compensation_radius_m", 0.0);
      auto_declare<double>("friction_compensation_stiffness", 0.0);
      auto_declare<bool>("friction_compensation_estimated_geometry", false);
      for (const auto & [name, field] : iac1_parameters) {
        auto_declare<double>(name, (*iac1_).*field);
      }
    } else if (hybrid_) {
      for (const auto & [name, field] : hybrid_parameters) {
        auto_declare<double>(name, (*hybrid_).*field);
      }
    } else {
      auto_declare<double>("run_duration", 6.0);
    }
    auto_declare<double>("force_ramp", 2.0);
    auto_declare<double>("contact_loss", iac1_ ? 0.25 : 0.5);
    return Callback::SUCCESS;
  }

  Configuration command_interface_configuration() const override
  {
    Configuration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & joint : joints_) {
      config.names.push_back(joint + "/effort");
    }
    return config;
  }

  Configuration state_interface_configuration() const override
  {
    Configuration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & joint : joints_) {
      config.names.push_back(joint + "/position");
      config.names.push_back(joint + "/velocity");
    }
    for (const auto * axis : {"/force.x", "/force.y", "/force.z"}) {
      config.names.push_back(sensor_ + axis);
    }
    if (friction_mu_ > 0.0) {
      config.names.insert(config.names.end(), {"fr3/analytic_tangential_force",
        "fr3/analytic_normal_force"});
    }
    return config;
  }

  Callback on_configure(const State &) override
  {
    const auto node = get_node();
    try {
      sensor_ = node->get_parameter("force_sensor").as_string();
      const auto flange = node->get_parameter("flange_frame").as_string();
      const auto flange_to_tool = node->get_parameter("flange_to_tool").as_double_array();
      const auto tool_to_stiffness = node->get_parameter("tool_to_stiffness").as_double_array();
      if (flange_to_tool.empty() != tool_to_stiffness.empty()) {
        throw std::invalid_argument("Set both tool transforms or leave both unset");
      }
      use_robot_transforms_ = flange_to_tool.empty();
      if (!use_robot_transforms_) {
        flange_to_tool_ = read_transform(flange_to_tool);
        tool_to_stiffness_ = read_transform(tool_to_stiffness);
      }
      const auto pose = node->get_parameter("contact_pose").as_double_array();
      require_contact_pose_ = node->get_parameter("require_contact_pose").as_bool();
      target_ = node->get_parameter("force_target").as_double();
      max_measured_force_ = node->get_parameter("max_measured_force").as_double();
      max_vertical_speed_ = node->get_parameter("max_vertical_speed").as_double();
      kp_ = node->get_parameter("force_kp").as_double();
      ramp_ = node->get_parameter("force_ramp").as_double();
      contact_loss_ = node->get_parameter("contact_loss").as_double();
      if (!iac1_) {
        ki_ = node->get_parameter("force_ki").as_double();
      }
      if (iac1_) {
        vertical_ = node->get_parameter("vertical_wrist").as_bool();
        align_wrist_until_contact_ = node->get_parameter("align_wrist_until_contact").as_bool();
        force_feedback_base_z_ = node->get_parameter("force_feedback_base_z").as_bool();
        friction_mu_ = node->get_parameter("friction_compensation_mu").as_double();
        friction_radius_ = node->get_parameter("friction_compensation_radius_m").as_double();
        friction_stiffness_ = node->get_parameter("friction_compensation_stiffness").as_double();
        estimated_friction_geometry_ =
          node->get_parameter("friction_compensation_estimated_geometry").as_bool();
        if (!std::isfinite(friction_mu_) || friction_mu_ < 0.0 ||
          (estimated_friction_geometry_ && friction_mu_ == 0.0) ||
          (friction_mu_ > 0.0 && (force_feedback_base_z_ ||
          !std::isfinite(friction_radius_) || friction_radius_ <= 0.0 ||
          !std::isfinite(friction_stiffness_) || friction_stiffness_ <= 0.0)))
        {
          throw std::invalid_argument("Invalid friction compensation settings");
        }
        for (const auto & [name, field] : iac1_parameters) {
          (*iac1_).*field = node->get_parameter(name).as_double();
        }
        if (!iac1_->valid(max_vertical_speed_, max_tool_travel)) {
          throw std::invalid_argument("Invalid IAC1 trajectory, estimator gains, or limits");
        }
        duration_ = iac1_->run_seconds;
      } else if (hybrid_) {
        for (const auto & [name, field] : hybrid_parameters) {
          (*hybrid_).*field = node->get_parameter(name).as_double();
        }
        if (!hybrid_->valid()) {
          throw std::invalid_argument("Invalid hybrid x trajectory, gains, or limits");
        }
        duration_ = hybrid_->motion_seconds + hybrid_->hold_seconds + ramp_;
      } else {
        duration_ = node->get_parameter("run_duration").as_double();
      }
      for (const double value : {target_, kp_, ki_, duration_, ramp_, contact_loss_}) {
        if (!std::isfinite(value) || value < 0.0) {
          throw std::invalid_argument("Force and timing parameters must be finite and nonnegative");
        }
      }
      if (sensor_.empty() || pose.size() != joints_.size() || target_ < 0.5 || target_ > 10.0 ||
        ramp_ <= 0.0 || (!iac1_ && duration_ < 2.0 * ramp_) || contact_loss_ > target_)
      {
        throw std::invalid_argument("Invalid force target, ramp, contact threshold, sensor, or pose");
      }
      if (!std::isfinite(max_vertical_speed_) || max_vertical_speed_ <= 0.0) {
        throw std::invalid_argument("max_vertical_speed must be finite and positive");
      }
      if (!std::isfinite(max_measured_force_) || max_measured_force_ <= 0.0) {
        throw std::invalid_argument("max_measured_force must be finite and positive");
      }

      model_ = pinocchio::Model{};
      pinocchio::urdf::buildModelFromXML(get_robot_description(), model_);
      if (hybrid_ || iac1_) {
        model_.gravity.setZero();
      }
      if (model_.nq != 7 || model_.nv != 7 || !model_.existFrame(flange)) {
        throw std::invalid_argument("Expected a seven-joint FR3 model containing the flange frame");
      }
      flange_frame_ = model_.getFrameId(flange);
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        joints_[i] = "fr3_joint" + std::to_string(i + 1);
        if (!model_.existJointName(joints_[i])) {
          throw std::invalid_argument("Missing model joint " + joints_[i]);
        }
        const auto & joint = model_.joints[model_.getJointId(joints_[i])];
        if (joint.nq() != 1 || joint.nv() != 1 || !std::isfinite(pose[i])) {
          throw std::invalid_argument("Invalid contact pose or model joint " + joints_[i]);
        }
        q_index_[i] = joint.idx_q();
        v_index_[i] = joint.idx_v();
        if (pose[i] < model_.lowerPositionLimit[q_index_[i]] ||
          pose[i] > model_.upperPositionLimit[q_index_[i]])
        {
          throw std::invalid_argument("Contact pose outside model limits for " + joints_[i]);
        }
        contact_pose_[i] = pose[i];
      }
      data_ = std::make_unique<pinocchio::Data>(model_);
      q_.setZero(model_.nq);
      dq_.setZero(model_.nv);
      jacobian_.setZero(6, model_.nv);
      if (iac1_) {
        iac1_->prepare(model_.nq, model_.nv);
      }
      auto publisher = rclcpp::create_publisher<Telemetry>(
        *node, "~/force_tracking", rclcpp::QoS(10));
      telemetry_ = std::make_unique<realtime_tools::RealtimePublisher<Telemetry>>(publisher);
      telemetry_->lock();
      telemetry_->msg_.data.resize(iac1_ ? 28 + (vertical_ || friction_mu_ > 0.0) +
        (friction_mu_ > 0.0 ? 3 : 0) + (estimated_friction_geometry_ ? 1 : 0) : hybrid_ ? 21 : 17);
      telemetry_->unlock();
      state_subscription_.reset();
      robot_transforms_.writeFromNonRT(RobotTransforms{});
      if (use_robot_transforms_) {
        const auto topic = node->get_parameter("robot_state_topic").as_string();
        state_subscription_ = node->create_subscription<franka_msgs::msg::FrankaRobotState>(
          topic, rclcpp::SensorDataQoS().keep_last(1),
          [this](const franka_msgs::msg::FrankaRobotState & state) {
            cache_robot_transforms(state);
          });
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node->get_logger(), "Cannot configure Cartesian force controller: %s", error.what());
      return Callback::ERROR;
    }
    return Callback::SUCCESS;
  }

  Callback on_activate(const State &) override
  {
    if (use_robot_transforms_) {
      const auto & transforms = *robot_transforms_.readFromRT();
      if (std::chrono::steady_clock::now() - transforms.received > std::chrono::seconds(1)) {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "No recent valid tool transforms on robot_state_topic. Check the Franka state broadcaster");
        return Callback::ERROR;
      }
      flange_to_tool_ = transforms.flange_to_tool;
      tool_to_stiffness_ = transforms.tool_to_stiffness;
    }
    try {
      const auto command_names = command_interface_configuration().names;
      const auto state_names = state_interface_configuration().names;
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        efforts_[i] = find_interface(command_interfaces_, command_names[i]);
        positions_[i] = find_interface(state_interfaces_, state_names[2 * i]);
        velocities_[i] = find_interface(state_interfaces_, state_names[2 * i + 1]);
      }
      for (std::size_t i = 0; i < forces_.size(); ++i) {
        forces_[i] = find_interface(state_interfaces_, state_names[2 * joints_.size() + i]);
      }
      if (friction_mu_ > 0.0) {
        analytic_force_indices_[0] = find_interface(state_interfaces_, "fr3/analytic_tangential_force");
        analytic_force_indices_[1] = find_interface(state_interfaces_, "fr3/analytic_normal_force");
      }
    } catch (const std::invalid_argument & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
      return Callback::ERROR;
    }
    Eigen::Vector3d force;
    if (!read_state(force)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Could not read valid joint and force states");
      return Callback::ERROR;
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      start_[i] = q_[q_index_[i]];
    }
    joint6_reference_ = start_[joint6];
    predicted_friction_ = 0.0;
    friction_angle_ = 0.0;
    if (!stationary_at(require_contact_pose_ ? contact_pose_ : start_)) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Start stationary within joint limits and, if required, within 0.02 rad of contact_pose");
      return Callback::ERROR;
    }

    previous_.fill(0.0);
    tare_sum_.setZero();
    tare_.setZero();
    tare_time_ = 0.0;
    elapsed_ = 0.0;
    phase_elapsed_ = 0.0;
    contact_time_ = 0.0;
    contact_confirmed_ = false;
    contact_start_ = 0.0;
    integral_ = 0.0;
    preload_ = 0.0;
    tool_position_.setZero();
    origin_.setZero();
    measured_ = 0.0;
    reference_ = 0.0;
    compression_ = 0.0;
    vertical_speed_ = 0.0;
    horizontal_speed_ = 0.0;
    publish_elapsed_ = 0.0;
    phase_ = Phase::taring;
    origin_pending_ = true;
    if (hybrid_) {
      hybrid_->reset(0.0);
    }
    if (iac1_) {
      iac1_->reset(Eigen::Vector2d::Zero());
    }
    return write_efforts(previous_) ? Callback::SUCCESS : Callback::ERROR;
  }

  Callback on_deactivate(const State &) override
  {
    previous_.fill(0.0);
    return write_efforts(previous_) ? Callback::SUCCESS : Callback::ERROR;
  }

  Result update(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    const double dt = period.seconds();
    if (dt <= 0.0) {
      return Result::OK;
    }
    const double step = 100.0 * std::min(dt, 0.001);
    if (terminal_phase(phase_)) {
      return ramp_down(dt, step);
    }
    Eigen::Vector3d sensor_force;
    if (dt > 0.02 || !read_state(sensor_force)) {
      return stop(Phase::invalid_state, dt, step);
    }

    jacobian_.setZero();
    pinocchio::computeJointJacobians(model_, *data_, q_);
    pinocchio::updateFramePlacement(model_, *data_, flange_frame_);
    pinocchio::getFrameJacobian(
      model_, *data_, flange_frame_, pinocchio::LOCAL_WORLD_ALIGNED, jacobian_);
    const auto flange = data_->oMf[flange_frame_];
    const auto tool = flange * flange_to_tool_;
    tool_position_ = tool.translation();
    const Eigen::Vector3d force = -(tool.rotation() * tool_to_stiffness_.rotation()) * sensor_force;
    if (!tool_position_.allFinite() || !force.allFinite() || !jacobian_.allFinite()) {
      return stop(Phase::invalid_state, dt, step);
    }
    elapsed_ += dt;
    Eigen::Vector2d planar_force(force.x(), force.z());
    if (friction_mu_ > 0.0) {
      for (std::size_t i = 0; i < analytic_force_indices_.size(); ++i) {
        const auto component = state_interfaces_[analytic_force_indices_[i]].get_optional();
        if (!component || !std::isfinite(*component) || (i == 1 && *component < 0.0)) {
          return stop(Phase::invalid_state, dt, step);
        }
        analytic_force_[i] = *component;
      }
      planar_force = analytic_force_;
    }
    const Eigen::Vector2d planar_position(tool_position_.x(), tool_position_.z());
    Eigen::Vector2d tared_force = planar_force - tare_;
    const bool magnitude_feedback = iac1_ && !force_feedback_base_z_;
    measured_ = magnitude_feedback ? tared_force.norm() : tared_force.y();
    if (!std::isfinite(measured_) || std::abs(measured_) > max_measured_force_) {
      return stop(Phase::force_limit, dt, step);
    }

    // Shift the flange Jacobian to the tool point without changing the world-aligned axes.
    const Eigen::Vector3d offset = tool_position_ - flange.translation();
    Eigen::Matrix<double, 1, 7> z_jacobian;
    PlanarJacobian planar_jacobian;
    for (Eigen::Index i = 0; i < z_jacobian.size(); ++i) {
      const Eigen::Vector3d tool_shift = jacobian_.col(i).tail<3>().cross(offset);
      z_jacobian[i] = jacobian_(2, i) + tool_shift.z();
      if (hybrid_ || iac1_) {
        planar_jacobian(0, i) = jacobian_(0, i) + tool_shift.x();
      }
    }
    if (!z_jacobian.allFinite() ||
      std::hypot(z_jacobian[v_index_[joint2]], z_jacobian[v_index_[joint4]]) < 0.05)
    {
      return stop(Phase::jacobian_limit, dt, step);
    }
    vertical_speed_ = (z_jacobian * dq_).value();
    if (!std::isfinite(vertical_speed_) || std::abs(vertical_speed_) > max_vertical_speed_) {
      return stop(Phase::speed_limit, dt, step);
    }
    const std::array<int, 2> active_v{v_index_[joint2], v_index_[joint4]};
    Eigen::Matrix2d active_jacobian;
    if (iac1_) {
      planar_jacobian.row(1) = z_jacobian;
      active_jacobian.col(0) = planar_jacobian.col(active_v[0]);
      active_jacobian.col(1) = planar_jacobian.col(active_v[1]);
      if (!iac1_->usable(active_jacobian)) {
        return stop(Phase::jacobian_limit, dt, step);
      }
      horizontal_speed_ = planar_jacobian.row(0).dot(dq_);
      if (!std::isfinite(horizontal_speed_) || std::abs(horizontal_speed_) > iac1_->max_x_speed) {
        return stop(Phase::x_speed_limit, dt, step);
      }
    }

    if (origin_pending_) {
      origin_ = tool_position_;
      origin_pending_ = false;
      if (hybrid_) {
        hybrid_->reference_x = origin_.x();
      }
      if (iac1_) {
        iac1_->reset(planar_position);
      }
    }
    const Eigen::Vector3d displacement = tool_position_ - origin_;
    bool outside_workspace = std::hypot(displacement.x(), displacement.z()) > max_tool_travel;
    if (iac1_ && contact_confirmed_) {
      const double x_travel = planar_position.x() - iac1_->start.x();
      outside_workspace = std::abs(displacement.z()) > max_tool_travel ||
        x_travel < std::min(0.0, iac1_->x_offset) - max_tool_travel ||
        x_travel > std::max(0.0, iac1_->x_offset) + max_tool_travel;
    } else if (hybrid_ && phase_ == Phase::force_control) {
      outside_workspace = std::abs(displacement.z()) > max_tool_travel ||
        displacement.x() < std::min(0.0, hybrid_->x_offset) - hybrid_->max_error ||
        displacement.x() > std::max(0.0, hybrid_->x_offset) + hybrid_->max_error;
    }
    if (outside_workspace) {
      return stop(Phase::workspace_limit, dt, step);
    }
    if (!active_joints_in_bounds()) {
      return stop(Phase::joint_limit, dt, step);
    }

    phase_elapsed_ += dt;
    if (phase_ == Phase::taring) {
      if (stationary_at(start_)) {
        tare_sum_ += planar_force * dt;
        tare_time_ += dt;
      } else {
        tare_sum_.setZero();
        tare_time_ = 0.0;
      }
      if (tare_time_ >= tare_duration) {
        tare_ = tare_sum_ / tare_time_;
        if (friction_mu_ > 0.0) {
          tare_.setZero();
        }
        tared_force = planar_force - tare_;
        measured_ = magnitude_feedback ? tared_force.norm() : tared_force.y();
        if (std::abs(measured_) > max_measured_force_) {
          return stop(Phase::force_limit, dt, step);
        }
        phase_ = Phase::force_control;
        phase_elapsed_ = 0.0;
        const double preload_signal = iac1_ ? iac1_->nominal_normal().dot(tared_force) : measured_;
        preload_ = std::clamp(preload_signal, 0.0, 10.0);
        handoff_effort_ = previous_;
        if (hybrid_) {
          origin_.x() = tool_position_.x();
          hybrid_->reset(origin_.x());
        }
        if (iac1_) {
          origin_ = tool_position_;
          iac1_->reset(planar_position);
        }
      } else if (phase_elapsed_ >= tare_timeout) {
        return stop(Phase::tare_timeout, dt, step);
      }
    }

    reference_ = 0.0;
    double raw_force = 0.0;
    if (iac1_ && phase_ == Phase::force_control) {
      Eigen::Vector2d friction_compensation = Eigen::Vector2d::Zero();
      if (friction_mu_ > 0.0) {
        // Use the effective angle available before advancing IAC1E2 for this sample.
        const double angle = estimated_friction_geometry_ ? iac1_->effective_angle : 0.0;
        const Eigen::Vector2d tangent(std::cos(angle), std::sin(angle));
        const Eigen::Vector2d normal(-tangent.y(), tangent.x());
        const auto contact_tangent =
          (tangent.transpose() * planar_jacobian - friction_radius_ * jacobian_.row(4)).eval();
        const double limit = friction_mu_ * std::max(0.0, normal.dot(analytic_force_));
        predicted_friction_ = std::clamp(
          predicted_friction_ * std::cos(angle - friction_angle_) -
          friction_stiffness_ * dt * contact_tangent.dot(dq_), -limit, limit);
        friction_angle_ = angle;
        const Eigen::Vector2d contact_active(
          contact_tangent[active_v[0]], contact_tangent[active_v[1]]);
        friction_compensation = -predicted_friction_ *
          active_jacobian.inverse().transpose() * contact_active;
      }
      const auto status = update_iac1(
        planar_position, tared_force, active_jacobian, active_v, dt, friction_compensation);
      if (status != Phase::force_control) {
        return stop(status, dt, step);
      }
    } else if (phase_ == Phase::force_control) {
      if (!contact_confirmed_) {
        if (phase_elapsed_ >= 4.0 || std::abs(displacement.z()) >= no_contact_travel) {
          return stop(Phase::no_contact, dt, step);
        }
        if (phase_elapsed_ > 0.0) {
          contact_time_ = measured_ >= std::max(0.5, contact_loss_) ? contact_time_ + dt : 0.0;
          contact_confirmed_ = contact_time_ >= 0.03;
        }
      }
      const double unload_start = hybrid_ ? hybrid_->motion_seconds + hybrid_->hold_seconds :
        duration_ - ramp_;
      const bool unloading = phase_elapsed_ >= unload_start;
      const bool contact_lost = contact_confirmed_ && measured_ < contact_loss_;
      if (phase_elapsed_ >= duration_ || (unloading && contact_lost)) {
        return stop(Phase::complete, dt, step);
      }
      if (contact_lost) {
        return stop(Phase::contact_lost, dt, step);
      }
      const double unload_force = hybrid_ ? preload_ : 0.0;
      reference_ = unloading ? unload_force +
        (target_ - unload_force) * smooth_step((duration_ - phase_elapsed_) / ramp_) :
        preload_ + smooth_step(phase_elapsed_ / ramp_) * (target_ - preload_);
      raw_force = reference_ + kp_ * (reference_ - measured_) + integral_;
      compression_ = std::clamp(raw_force, 0.0, 10.0);
    } else {
      compression_ = 0.0;
    }
    if (!std::isfinite(raw_force)) {
      return stop(Phase::invalid_state, dt, step);
    }

    double wrench_x = 0.0;
    if (hybrid_ && phase_ == Phase::force_control) {
      planar_jacobian.row(1) = z_jacobian;
      const auto status = hybrid_->update(
        model_, *data_, q_, dq_, planar_jacobian, active_v,
        tool_position_.x(), phase_elapsed_, dt);
      switch (status) {
        case HybridMotionStatus::ok:
          wrench_x = hybrid_->wrench_x;
          break;
        case HybridMotionStatus::jacobian_limit:
          return stop(Phase::jacobian_limit, dt, step);
        case HybridMotionStatus::tracking_limit:
          return stop(Phase::x_tracking_limit, dt, step);
        case HybridMotionStatus::speed_limit:
          return stop(Phase::x_speed_limit, dt, step);
        case HybridMotionStatus::invalid_state:
          return stop(Phase::invalid_state, dt, step);
      }
    }

    std::optional<WristReference> wrist;
    if ((vertical_ || (align_wrist_until_contact_ && !contact_confirmed_)) &&
      phase_ == Phase::force_control)
    {
      wrist = vertical_reference(flange.rotation().col(2));
      if (!wrist) {
        return stop(Phase::invalid_state, dt, step);
      }
      joint6_reference_ = wrist->position[1];
    }
    const double blend = smooth_step(phase_elapsed_ / transition_duration);
    Joints command{};
    bool active_limited = false;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const double position_error = start_[i] - q_[q_index_[i]];
      const bool active = active_joint(i);
      const bool tracking_wrist = wrist && (i == joint5 || i == joint6);
      const double excursion = iac1_ && (active || tracking_wrist) ? iac1_->joint_excursion :
        hybrid_ && active && phase_ == Phase::force_control ?
        (i == joint2 ? hybrid_->joint2_excursion : hybrid_->joint4_excursion) :
        (active ? 0.10 : 0.08);
      if (std::abs(position_error) > excursion) {
        return stop(Phase::joint_limit, dt, step);
      }
      const double velocity = dq_[v_index_[i]];
      double raw = hold_kp[i] * position_error - hold_kd[i] * velocity;
      if (active && phase_ == Phase::force_control) {
        const auto index = v_index_[i];
        const double force_effort = iac1_ ? iac1_->wrench.dot(planar_jacobian.col(index)) :
          -compression_ * z_jacobian[index] +
          (hybrid_ ? wrench_x * planar_jacobian(0, index) : 0.0);
        raw = handoff_effort_[i] + blend * (force_effort - handoff_effort_[i]);
      } else if (tracking_wrist) {
        const auto index = i - joint5;
        raw = hold_kp[i] * (wrist->position[index] - q_[q_index_[i]]) +
          hold_kd[i] * (wrist->velocity[index] - velocity);
      }
      if (!std::isfinite(raw)) {
        return stop(Phase::invalid_state, dt, step);
      }
      const double bounded = std::clamp(raw, -effort_limit[i], effort_limit[i]);
      command[i] = std::clamp(bounded, previous_[i] - step, previous_[i] + step);
      active_limited |= active && command[i] != raw;
    }

    const double error = reference_ - measured_;
    const bool can_integrate = (raw_force > 0.0 && raw_force < 10.0) ||
      (raw_force >= 10.0 && error < 0.0) || (raw_force <= 0.0 && error > 0.0);
    if (!iac1_ && phase_ == Phase::force_control && contact_confirmed_ &&
      blend >= 1.0 && !active_limited && can_integrate)
    {
      integral_ = std::clamp(integral_ + ki_ * dt * error, -2.0, 2.0);
    }
    if (hybrid_ && phase_ == Phase::force_control && blend >= 1.0 && !active_limited) {
      hybrid_->integral = hybrid_->next_integral;
    }
    if (!write_efforts(command)) {
      write_efforts(Joints{});
      return Result::ERROR;
    }
    previous_ = command;
    publish(dt);
    if (iac1_ && contact_confirmed_ && blend >= 1.0 && !active_limited) {
      iac1_->estimate += dt * iac1_->estimate_rate;
    }
    return Result::OK;
  }

private:
  Phase update_iac1(
    const Eigen::Vector2d & position, const Eigen::Vector2d & force,
    const Eigen::Matrix2d & jacobian, const std::array<int, 2> & active_v, double dt,
    const Eigen::Vector2d & friction_compensation)
  {
    const Eigen::Vector2d normal = iac1_->nominal_normal();
    bool first_contact = false;
    if (!contact_confirmed_) {
      if (phase_elapsed_ > 0.0) {
        contact_time_ = normal.dot(force) >= 0.5 ? contact_time_ + dt : 0.0;
      }
      first_contact = contact_time_ >= 0.03;
      if (first_contact) {
        contact_confirmed_ = true;
        contact_start_ = phase_elapsed_;
        iac1_->reset(position);
        if (std::abs(position.y() + iac1_->z_offset - origin_.z()) > max_tool_travel) {
          return Phase::workspace_limit;
        }
      } else if (phase_elapsed_ >= 4.0 || (position - iac1_->start).norm() >= no_contact_travel) {
        return Phase::no_contact;
      }
    }

    if (!contact_confirmed_) {
      reference_ = preload_ + smooth_step(phase_elapsed_ / ramp_) * (target_ - preload_);
      compression_ = reference_;
      iac1_->wrench = -compression_ * normal;
      return iac1_->wrench.norm() <= iac1_->max_wrench ? Phase::force_control : Phase::wrench_limit;
    }

    if (measured_ < contact_loss_) {
      return Phase::contact_lost;
    }
    const double elapsed = phase_elapsed_ - contact_start_;
    if (elapsed >= duration_) {
      return Phase::complete;
    }
    reference_ = target_;
    const double raw_compression = reference_ + kp_ * (reference_ - measured_);
    if (!std::isfinite(raw_compression)) {
      return Phase::invalid_state;
    }
    // IAC1E2 uses signed compression with an upper bound.
    compression_ = std::min(raw_compression, 10.0);
    const Eigen::Vector2d active_velocity(dq_[active_v[0]], dq_[active_v[1]]);
    switch (iac1_->update(
        model_, *data_, q_, active_velocity, jacobian, {q_index_[joint2], q_index_[joint4]},
        active_v, flange_frame_, flange_to_tool_, position, measured_, compression_, elapsed,
        first_contact, friction_compensation))
    {
      case Iac1Status::ok:
        return Phase::force_control;
      case Iac1Status::jacobian_limit:
        return Phase::jacobian_limit;
      case Iac1Status::angle_limit:
        return Phase::angle_limit;
      case Iac1Status::acceleration_limit:
        return Phase::acceleration_limit;
      case Iac1Status::wrench_limit:
        return Phase::wrench_limit;
      case Iac1Status::invalid:
        return Phase::invalid_state;
    }
    return Phase::invalid_state;
  }

  void cache_robot_transforms(const franka_msgs::msg::FrankaRobotState & state)
  {
    const auto as_transform = [](const auto & pose) {
      const auto & p = pose.position;
      const auto & q = pose.orientation;
      return read_transform(std::array<double, 7>{p.x, p.y, p.z, q.x, q.y, q.z, q.w});
    };
    RobotTransforms transforms;
    try {
      transforms.flange_to_tool = as_transform(state.f_t_ee.pose);
      transforms.tool_to_stiffness = as_transform(state.ee_t_k.pose);
      transforms.received = std::chrono::steady_clock::now();
    } catch (const std::invalid_argument &) {
      // An invalid sample also invalidates the previous transform snapshot.
    }
    robot_transforms_.writeFromNonRT(transforms);
  }

  bool read_state(Eigen::Vector3d & force)
  {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto position = state_interfaces_[positions_[i]].get_optional();
      const auto velocity = state_interfaces_[velocities_[i]].get_optional();
      if (!position || !velocity || !std::isfinite(*position) || !std::isfinite(*velocity)) {
        return false;
      }
      q_[q_index_[i]] = *position;
      dq_[v_index_[i]] = *velocity;
    }
    for (std::size_t i = 0; i < forces_.size(); ++i) {
      const auto value = state_interfaces_[forces_[i]].get_optional();
      if (!value || !std::isfinite(*value)) {
        return false;
      }
      force[i] = *value;
    }
    return true;
  }

  bool active_joints_in_bounds() const
  {
    const double q2 = q_[q_index_[joint2]];
    const double q4 = q_[q_index_[joint4]];
    return q2 > -1.8061 && q2 < 1.8061 && q4 > -3.0470 && q4 < -0.1469;
  }

  bool stationary_at(const Joints & pose) const
  {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto index = q_index_[i];
      if (q_[index] < model_.lowerPositionLimit[index] ||
        q_[index] > model_.upperPositionLimit[index] ||
        std::abs(q_[index] - pose[i]) > pose_tolerance ||
        std::abs(dq_[v_index_[i]]) > stationary_speed)
      {
        return false;
      }
    }
    return active_joints_in_bounds();
  }

  bool write_efforts(const Joints & command)
  {
    bool success = true;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      success = command_interfaces_[efforts_[i]].set_value(command[i]) && success;
    }
    return success;
  }

  Result stop(Phase phase, double dt, double step)
  {
    phase_ = phase;
    reference_ = 0.0;
    compression_ = 0.0;
    if (hybrid_) {
      hybrid_->wrench_x = 0.0;
    }
    if (iac1_) {
      iac1_->wrench.setZero();
    }
    publish_elapsed_ = 0.02;
    return ramp_down(dt, step);
  }

  Result ramp_down(double dt, double step)
  {
    for (auto & torque : previous_) {
      torque -= std::clamp(torque, -step, step);
    }
    if (!write_efforts(previous_)) {
      write_efforts(Joints{});
      return Result::ERROR;
    }
    publish(dt);
    return Result::OK;
  }

  void publish(double dt)
  {
    publish_elapsed_ += dt;
    if (publish_elapsed_ < 0.02 || !telemetry_->trylock()) {
      return;
    }
    publish_elapsed_ = 0.0;
    auto & values = telemetry_->msg_.data;
    values[0] = elapsed_;
    values[1] = target_;
    values[2] = reference_;
    values[3] = measured_;
    values[4] = compression_;
    values[5] = tool_position_.x();
    values[6] = tool_position_.z();
    const auto reported_phase = iac1_ && phase_ == Phase::force_control && !contact_confirmed_ ?
      Phase::seeking_contact : phase_;
    values[7] = static_cast<double>(reported_phase);
    std::copy(previous_.begin(), previous_.end(), values.begin() + 8);
    values[15] = vertical_speed_;
    values[16] = max_vertical_speed_;
    if (hybrid_) {
      values[17] = hybrid_->reference_x;
      values[18] = hybrid_->reference_velocity;
      values[19] = hybrid_->measured_velocity;
      values[20] = hybrid_->wrench_x;
    }
    if (iac1_) {
      values[17] = iac1_->reference.x();
      values[18] = iac1_->reference_velocity.x();
      values[19] = horizontal_speed_;
      values[20] = iac1_->wrench.x();
      values[21] = iac1_->reference.y();
      values[22] = iac1_->reference_velocity.y();
      values[23] = iac1_->wrench.y();
      values[24] = iac1_->effective_angle;
      values[25] = iac1_->estimate;
      values[26] = iac1_->estimate_rate;
      values[27] = iac1_->nominal_angle;
      if (vertical_ || friction_mu_ > 0.0) {
        values[28] = vertical_ || !contact_confirmed_ ? joint6_reference_ : start_[joint6];
      }
      if (friction_mu_ > 0.0) {
        values[29] = analytic_force_.x();
        values[30] = analytic_force_.y();
        values[31] = -predicted_friction_;
      }
      if (estimated_friction_geometry_) {
        values[32] = friction_angle_;
      }
    }
    telemetry_->unlockAndPublish();
  }

  std::optional<WristReference> vertical_reference(const Eigen::Vector3d & shaft) const
  {
    const auto angular = jacobian_.bottomRows<3>();
    const Eigen::Vector3d down = -Eigen::Vector3d::UnitZ();
    const Eigen::Vector3d axis5 = angular.col(v_index_[joint5]);
    const Eigen::Vector3d axis6 = angular.col(v_index_[joint6]);
    // Joint 5 turns joint 6's axis horizontal, then joint 6 aligns the shaft with base -Z.
    Eigen::Vector3d target_axis6 = axis5.cross(down);
    const double axis_norm = target_axis6.norm();
    if (!std::isfinite(axis_norm) || axis_norm < 1e-3) {
      return std::nullopt;
    }
    target_axis6 /= axis6.dot(target_axis6) < 0.0 ? -axis_norm : axis_norm;
    const double delta5 = std::atan2(axis5.dot(axis6.cross(target_axis6)), axis6.dot(target_axis6));
    const Eigen::Vector3d turned_shaft = Eigen::AngleAxisd(delta5, axis5) * shaft;
    const double delta6 = std::atan2(target_axis6.dot(turned_shaft.cross(down)), turned_shaft.dot(down));

    Eigen::Vector3d upstream_omega = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < joint5; ++i) {
      upstream_omega += angular.col(v_index_[i]) * dq_[v_index_[i]];
    }
    const auto horizontal_axis5 = axis5.head<2>();
    const WristReference reference{
      {q_[q_index_[joint5]] + delta5, q_[q_index_[joint6]] + delta6},
      {-upstream_omega.head<2>().dot(horizontal_axis5) / horizontal_axis5.squaredNorm(),
        -upstream_omega.dot(target_axis6)},
    };
    if (!reference.position.allFinite() || !reference.velocity.allFinite()) {
      return std::nullopt;
    }
    for (std::size_t i : {joint5, joint6}) {
      const int q_index = q_index_[i];
      if (reference.position[i - joint5] <= model_.lowerPositionLimit[q_index] ||
        reference.position[i - joint5] >= model_.upperPositionLimit[q_index])
      {
        return std::nullopt;
      }
    }
    return reference;
  }

  std::string sensor_;
  std::array<std::string, 7> joints_;
  std::array<std::size_t, 7> positions_{}, velocities_{}, efforts_{};
  std::array<std::size_t, 3> forces_{};
  std::array<int, 7> q_index_{}, v_index_{};
  Joints contact_pose_{}, start_{}, previous_{}, handoff_effort_{};
  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  pinocchio::FrameIndex flange_frame_{};
  pinocchio::SE3 flange_to_tool_{pinocchio::SE3::Identity()};
  pinocchio::SE3 tool_to_stiffness_{pinocchio::SE3::Identity()};
  Eigen::VectorXd q_, dq_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian_;
  Eigen::Vector3d tool_position_, origin_;
  std::optional<HybridContact> hybrid_;
  std::optional<Iac1Tracking> iac1_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Telemetry>> telemetry_;
  realtime_tools::RealtimeBuffer<RobotTransforms> robot_transforms_;
  rclcpp::Subscription<franka_msgs::msg::FrankaRobotState>::SharedPtr state_subscription_;
  bool use_robot_transforms_{true};
  bool require_contact_pose_{false};
  bool vertical_{false};
  bool align_wrist_until_contact_{false};
  bool force_feedback_base_z_{false};
  bool origin_pending_{false};
  bool contact_confirmed_{false};
  Phase phase_{Phase::taring};
  double target_{}, max_measured_force_{}, max_vertical_speed_{};
  double kp_{}, ki_{}, duration_{}, ramp_{}, contact_loss_{};
  Eigen::Vector2d tare_sum_, tare_;
  double tare_time_{}, contact_start_{}, horizontal_speed_{};
  double elapsed_{}, phase_elapsed_{}, contact_time_{}, integral_{}, preload_{}, vertical_speed_{};
  double measured_{}, reference_{}, compression_{}, publish_elapsed_{};
  double joint6_reference_{};
  std::array<std::size_t, 2> analytic_force_indices_{};
  Eigen::Vector2d analytic_force_{Eigen::Vector2d::Zero()};
  double friction_mu_{}, friction_radius_{}, friction_stiffness_{}, predicted_friction_{};
  double friction_angle_{};
  bool estimated_friction_geometry_{false};
};

class CartesianHybridController : public CartesianForceController
{
public:
  CartesianHybridController() : CartesianForceController(HybridContact{}) {}
};

class CartesianForceVerticalController : public CartesianForceController
{
public:
  CartesianForceVerticalController() : CartesianForceController(true) {}
};

class CartesianHybridIac1Controller : public CartesianForceController
{
public:
  CartesianHybridIac1Controller() : CartesianForceController(Iac1Tracking{}) {}
};
}  // namespace fr3_contact_controller

PLUGINLIB_EXPORT_CLASS(
  fr3_contact_controller::CartesianForceController, controller_interface::ControllerInterface)
PLUGINLIB_EXPORT_CLASS(
  fr3_contact_controller::CartesianHybridController, controller_interface::ControllerInterface)
PLUGINLIB_EXPORT_CLASS(
  fr3_contact_controller::CartesianForceVerticalController, controller_interface::ControllerInterface)
PLUGINLIB_EXPORT_CLASS(
  fr3_contact_controller::CartesianHybridIac1Controller, controller_interface::ControllerInterface)
