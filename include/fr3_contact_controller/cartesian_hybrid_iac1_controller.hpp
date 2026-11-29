#pragma once

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include <array>

namespace fr3_contact_controller
{
enum class Iac1Status {ok, jacobian_limit, angle_limit, acceleration_limit, wrench_limit, invalid};

struct Iac1Tracking
{
  double x_offset{0.01};
  double z_offset{0.0};
  double nominal_angle{0.0};
  double initial_angle{0.0};
  double max_angle_offset{0.4363323130};
  double gamma{0.001};
  double kp{25.0};
  double kv{22.0};
  double max_acceleration{6.0};
  double difference_step{0.0001};
  double min_singular_value{0.05};
  double max_x_speed{0.5};
  double max_target_offset{0.10};
  double max_wrench{12.0};
  double trajectory_seconds{40.0};
  double run_seconds{40.0};
  double joint_excursion{0.30};

  Eigen::Vector2d start{Eigen::Vector2d::Zero()};
  Eigen::Vector2d reference{Eigen::Vector2d::Zero()};
  Eigen::Vector2d reference_velocity{Eigen::Vector2d::Zero()};
  Eigen::Vector2d wrench{Eigen::Vector2d::Zero()};
  double effective_angle{};
  double estimate{};
  double estimate_rate{};

  bool valid(double max_z_speed, double max_tool_travel) const;
  void prepare(int nq, int nv);
  void reset(const Eigen::Vector2d & position);
  Eigen::Vector2d nominal_normal() const;
  bool usable(const Eigen::Matrix2d & jacobian) const;
  Iac1Status update(
    const pinocchio::Model & model, pinocchio::Data & data,
    const Eigen::VectorXd & q, const Eigen::Vector2d & active_velocity,
    const Eigen::Matrix2d & jacobian, const std::array<int, 2> & active_q,
    const std::array<int, 2> & active_v, pinocchio::FrameIndex flange_frame,
    const pinocchio::SE3 & flange_to_tool, const Eigen::Vector2d & position,
    double measured, double compression, double elapsed, bool first_contact,
    const Eigen::Vector2d & friction_compensation = Eigen::Vector2d::Zero());

private:
  Eigen::VectorXd sample_q_, reduced_velocity_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> sample_jacobian_;
};
}  // namespace fr3_contact_controller
