#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <Eigen/LU>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>

#include "fr3_contact_controller/cartesian_hybrid_iac1_controller.hpp"

namespace fr3_contact_controller
{
namespace
{
Eigen::Vector2d normal(double angle)
{
  return {-std::sin(angle), std::cos(angle)};
}

Eigen::Matrix2d task_inertia(
  const pinocchio::Model & model, pinocchio::Data & data,
  const Eigen::Ref<const Eigen::VectorXd> & q, const Eigen::Matrix2d & inverse_jacobian,
  const std::array<int, 2> & active)
{
  const auto & full_mass = pinocchio::crba(model, data, q);
  const auto first = active[0];
  const auto second = active[1];
  // CRBA fills the upper triangle of the mass matrix.
  const double coupling = full_mass(std::min(first, second), std::max(first, second));
  Eigen::Matrix2d mass;
  mass << full_mass(first, first), coupling, coupling, full_mass(second, second);
  return inverse_jacobian.transpose() * mass * inverse_jacobian;
}
}  // namespace

bool Iac1Tracking::valid(double max_z_speed, double max_tool_travel) const
{
  for (const double value : {
      max_angle_offset, gamma, max_acceleration, difference_step, min_singular_value,
      max_x_speed, max_target_offset, max_wrench, trajectory_seconds, run_seconds, joint_excursion})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      return false;
    }
  }
  return std::isfinite(kp) && kp >= 0.0 && std::isfinite(kv) && kv >= 0.0 &&
         std::isfinite(nominal_angle) && std::isfinite(initial_angle) &&
         std::abs(initial_angle - nominal_angle) <= max_angle_offset &&
         std::hypot(x_offset, z_offset) <= max_target_offset &&
         std::abs(z_offset) <= max_tool_travel && run_seconds >= trajectory_seconds &&
         1.875 * std::abs(x_offset) / trajectory_seconds <= max_x_speed &&
         1.875 * std::abs(z_offset) / trajectory_seconds <= max_z_speed;
}

void Iac1Tracking::prepare(int nq, int nv)
{
  sample_q_.resize(nq);
  reduced_velocity_.setZero(nv);
  sample_jacobian_.resize(6, nv);
}

void Iac1Tracking::reset(const Eigen::Vector2d & position)
{
  start = reference = position;
  reference_velocity.setZero();
  wrench.setZero();
  estimate = initial_angle;
  effective_angle = nominal_angle;
  estimate_rate = 0.0;
}

Eigen::Vector2d Iac1Tracking::nominal_normal() const
{
  return normal(nominal_angle);
}

bool Iac1Tracking::usable(const Eigen::Matrix2d & jacobian) const
{
  return jacobian.allFinite() && jacobian.jacobiSvd().singularValues()[1] >= min_singular_value;
}

Iac1Status Iac1Tracking::update(
  const pinocchio::Model & model, pinocchio::Data & data,
  const Eigen::VectorXd & q, const Eigen::Vector2d & active_velocity,
  const Eigen::Matrix2d & jacobian, const std::array<int, 2> & active_q,
  const std::array<int, 2> & active_v, pinocchio::FrameIndex flange_frame,
  const pinocchio::SE3 & flange_to_tool, const Eigen::Vector2d & position,
  double measured, double compression, double elapsed, bool first_contact,
  const Eigen::Vector2d & friction_compensation)
{
  // Differentiate along the active joint velocities with the held joints fixed.
  std::array<Eigen::Matrix2d, 2> sampled_jacobian, sampled_inertia;
  for (std::size_t i = 0; i < sampled_jacobian.size(); ++i) {
    const double step = i == 0 ? -difference_step : difference_step;
    sample_q_ = q;
    sample_q_[active_q[0]] += step * active_velocity.x();
    sample_q_[active_q[1]] += step * active_velocity.y();
    const Eigen::Ref<const Eigen::VectorXd> sample(sample_q_);
    pinocchio::computeJointJacobians(model, data, sample);
    const auto & flange = pinocchio::updateFramePlacement(model, data, flange_frame);
    const Eigen::Vector3d offset = flange.rotation() * flange_to_tool.translation();
    sample_jacobian_.setZero();
    pinocchio::getFrameJacobian(
      model, data, flange_frame, pinocchio::LOCAL_WORLD_ALIGNED, sample_jacobian_);
    for (std::size_t j = 0; j < active_v.size(); ++j) {
      const auto column = sample_jacobian_.col(active_v[j]);
      const Eigen::Vector3d linear = column.head<3>() + column.tail<3>().cross(offset);
      sampled_jacobian[i].col(j) << linear.x(), linear.z();
    }
    if (!usable(sampled_jacobian[i])) {
      return Iac1Status::jacobian_limit;
    }
    sampled_inertia[i] = task_inertia(model, data, sample, sampled_jacobian[i].inverse(), active_v);
  }
  const Eigen::Vector2d jacobian_bias =
    (sampled_jacobian[1] - sampled_jacobian[0]) * active_velocity / (2.0 * difference_step);
  const Eigen::Matrix2d inertia_rate =
    (sampled_inertia[1] - sampled_inertia[0]) / (2.0 * difference_step);

  const Eigen::Matrix2d inverse = jacobian.inverse();
  const Eigen::Ref<const Eigen::VectorXd> configuration(q);
  const Eigen::Matrix2d inertia = task_inertia(model, data, configuration, inverse, active_v);
  reduced_velocity_[active_v[0]] = active_velocity.x();
  reduced_velocity_[active_v[1]] = active_velocity.y();
  const Eigen::Ref<const Eigen::VectorXd> reduced_velocity(reduced_velocity_);
  const auto & nonlinear = pinocchio::nonLinearEffects(model, data, configuration, reduced_velocity);
  const Eigen::Vector2d coriolis(nonlinear[active_v[0]], nonlinear[active_v[1]]);
  const Eigen::Vector2d bias = inverse.transpose() * coriolis - inertia * jacobian_bias;

  const Eigen::Vector2d velocity = jacobian * active_velocity;
  const Eigen::Vector2d tangent(std::cos(nominal_angle), std::sin(nominal_angle));
  const double correction = gamma * tangent.dot(inertia * velocity);
  if (first_contact) {
    estimate = initial_angle + correction;
  }
  effective_angle = estimate - correction;
  if (!std::isfinite(effective_angle) || std::abs(effective_angle - nominal_angle) > max_angle_offset) {
    return Iac1Status::angle_limit;
  }

  const double s = std::clamp(elapsed / trajectory_seconds, 0.0, 1.0);
  const double blend = s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
  const double speed = 30.0 * s * s * (1.0 - s) * (1.0 - s) / trajectory_seconds;
  const double acceleration =
    60.0 * s * (1.0 - s) * (1.0 - 2.0 * s) / (trajectory_seconds * trajectory_seconds);
  const Eigen::Vector2d offset(x_offset, z_offset);
  reference = start + blend * offset;
  reference_velocity = speed * offset;
  const Eigen::Vector2d requested_acceleration =
    acceleration * offset + kp * (reference - position) + kv * (reference_velocity - velocity);
  if (!requested_acceleration.allFinite() || requested_acceleration.norm() > max_acceleration) {
    return Iac1Status::acceleration_limit;
  }

  const Eigen::Vector2d motion = inertia * requested_acceleration;
  const Eigen::Vector2d effective_normal = normal(effective_angle);
  estimate_rate = gamma * tangent.dot(
    motion + inertia_rate * velocity + effective_normal * (measured - compression));
  // In the reduced update law, the feedforward and the matching predicted load cancel.
  wrench = bias + motion - compression * effective_normal + friction_compensation;
  if (!std::isfinite(estimate_rate) || !wrench.allFinite()) {
    return Iac1Status::invalid;
  }
  return wrench.norm() <= max_wrench ? Iac1Status::ok : Iac1Status::wrench_limit;
}
}  // namespace fr3_contact_controller
