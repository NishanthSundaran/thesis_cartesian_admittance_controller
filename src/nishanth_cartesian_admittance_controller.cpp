// Copyright 2026 Nishanth Sundaran
// Licensed under the Apache License, Version 2.0

#include "nishanth_cartesian_admittance_controller/nishanth_cartesian_admittance_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

namespace nishanth_cartesian_admittance_controller
{

namespace
{
constexpr double kTwoPi = 2.0 * M_PI;
}  // namespace

CartesianAdmittanceController::CartesianAdmittanceController() = default;

controller_interface::CallbackReturn CartesianAdmittanceController::on_init()
{
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init failed: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianAdmittanceController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  params_ = param_listener_->get_params();

  if (params_.joints.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "'joints' parameter is empty");
    return controller_interface::CallbackReturn::ERROR;
  }
  n_joints_ = params_.joints.size();

  // --- robot_description: try param first, then fall back to node param ------
  std::string urdf = params_.robot_description;
  if (urdf.empty()) {
    if (get_node()->has_parameter("robot_description")) {
      urdf = get_node()->get_parameter("robot_description").as_string();
    }
  }
  if (urdf.empty()) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "robot_description is empty. Pass it via controller params or node parameter.");
    return controller_interface::CallbackReturn::ERROR;
  }

  std::string err;
  if (!buildKinematicsFromUrdf(urdf, err)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to build KDL chain: %s", err.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }

  if (kdl_chain_.getNrOfJoints() != n_joints_) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "KDL chain has %u joints but 'joints' param lists %zu",
      kdl_chain_.getNrOfJoints(), n_joints_);
    return controller_interface::CallbackReturn::ERROR;
  }

  fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(kdl_chain_);
  jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(kdl_chain_);
  q_kdl_.resize(static_cast<unsigned int>(n_joints_));
  jac_kdl_.resize(static_cast<unsigned int>(n_joints_));

  // --- publishers -----------------------------------------------------------
  pose_pub_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
    "~/cartesian_pose", rclcpp::SystemDefaultsQoS());
  pose_pub_rt_ = std::make_unique<PosePubRT>(pose_pub_);

  wrench_filt_pub_ = get_node()->create_publisher<geometry_msgs::msg::WrenchStamped>(
    "~/wrench_filtered", rclcpp::SystemDefaultsQoS());
  wrench_filt_pub_rt_ = std::make_unique<WrenchPubRT>(wrench_filt_pub_);

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Configured: %zu joints, chain %s -> %s, adaptive damping %s",
    n_joints_, params_.base_link.c_str(), params_.tip_link.c_str(),
    params_.adaptive_damping.enable ? "ON" : "OFF");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
CartesianAdmittanceController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cfg.names.reserve(n_joints_);
  for (const auto & j : params_.joints) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return cfg;
}

controller_interface::InterfaceConfiguration
CartesianAdmittanceController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cfg.names.reserve(2 * n_joints_ + 6);
  for (const auto & j : params_.joints) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_POSITION);
  }
  for (const auto & j : params_.joints) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  const std::string & ft = params_.ft_sensor_name;
  cfg.names.push_back(ft + "/force.x");
  cfg.names.push_back(ft + "/force.y");
  cfg.names.push_back(ft + "/force.z");
  cfg.names.push_back(ft + "/torque.x");
  cfg.names.push_back(ft + "/torque.y");
  cfg.names.push_back(ft + "/torque.z");
  return cfg;
}

controller_interface::CallbackReturn CartesianAdmittanceController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // --- cache state interface indexes (one-shot, avoids name lookups in update)
  joint_pos_state_idx_.assign(n_joints_, std::numeric_limits<std::size_t>::max());
  joint_vel_state_idx_.assign(n_joints_, std::numeric_limits<std::size_t>::max());

  auto find_idx = [this](const std::string & name) -> std::size_t {
    for (std::size_t i = 0; i < state_interfaces_.size(); ++i) {
      if (state_interfaces_[i].get_name() == name) {
        return i;
      }
    }
    return std::numeric_limits<std::size_t>::max();
  };

  for (std::size_t i = 0; i < n_joints_; ++i) {
    joint_pos_state_idx_[i] = find_idx(params_.joints[i] + "/" + hardware_interface::HW_IF_POSITION);
    joint_vel_state_idx_[i] = find_idx(params_.joints[i] + "/" + hardware_interface::HW_IF_VELOCITY);
    if (joint_pos_state_idx_[i] == std::numeric_limits<std::size_t>::max() ||
      joint_vel_state_idx_[i] == std::numeric_limits<std::size_t>::max())
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Missing state interfaces for joint '%s'", params_.joints[i].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  const std::string & ft = params_.ft_sensor_name;
  ft_state_idx_[0] = find_idx(ft + "/force.x");
  ft_state_idx_[1] = find_idx(ft + "/force.y");
  ft_state_idx_[2] = find_idx(ft + "/force.z");
  ft_state_idx_[3] = find_idx(ft + "/torque.x");
  ft_state_idx_[4] = find_idx(ft + "/torque.y");
  ft_state_idx_[5] = find_idx(ft + "/torque.z");
  for (std::size_t k = 0; k < 6; ++k) {
    if (ft_state_idx_[k] == std::numeric_limits<std::size_t>::max()) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Missing FT sensor state interface for '%s' (axis %zu)", ft.c_str(), k);
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  // --- reset integrator state, capture current TCP as reference --------------
  for (std::size_t i = 0; i < n_joints_; ++i) {
    q_kdl_(static_cast<unsigned int>(i)) = state_interfaces_[joint_pos_state_idx_[i]].get_value();
  }
  KDL::Frame ee;
  if (fk_solver_->JntToCart(q_kdl_, ee) < 0) {
    RCLCPP_ERROR(get_node()->get_logger(), "FK failed on activate");
    return controller_interface::CallbackReturn::ERROR;
  }
  cart_pos_ref_ = Eigen::Vector3d(ee.p.x(), ee.p.y(), ee.p.z());
  cart_pos_ = cart_pos_ref_;
  cart_vel_.setZero();
  force_filt_.setZero();

  // zero-output immediately
  for (std::size_t i = 0; i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(0.0);
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Activated at TCP (%.3f, %.3f, %.3f) m", cart_pos_ref_.x(), cart_pos_ref_.y(), cart_pos_ref_.z());
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianAdmittanceController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (std::size_t i = 0; i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type CartesianAdmittanceController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (param_listener_->is_old(params_)) {
    params_ = param_listener_->get_params();
  }

  const double dt = period.seconds();
  if (dt <= 0.0 || dt > 0.1) {
    // Skip bad dt (e.g., first tick or big stall) — hold zero command.
    for (std::size_t i = 0; i < command_interfaces_.size(); ++i) {
      command_interfaces_[i].set_value(0.0);
    }
    return controller_interface::return_type::OK;
  }

  // --- 1. Read joint state ---------------------------------------------------
  for (std::size_t i = 0; i < n_joints_; ++i) {
    q_kdl_(static_cast<unsigned int>(i)) = state_interfaces_[joint_pos_state_idx_[i]].get_value();
  }

  // --- 2. FK (for wrench rotation) + Jacobian --------------------------------
  KDL::Frame ee;
  if (fk_solver_->JntToCart(q_kdl_, ee) < 0) {
    return controller_interface::return_type::ERROR;
  }
  if (jac_solver_->JntToJac(q_kdl_, jac_kdl_) < 0) {
    return controller_interface::return_type::ERROR;
  }

  // --- 3. Read raw wrench (FT sensor frame) and rotate into base frame -------
  const Eigen::Vector3d f_ft(
    state_interfaces_[ft_state_idx_[0]].get_value(),
    state_interfaces_[ft_state_idx_[1]].get_value(),
    state_interfaces_[ft_state_idx_[2]].get_value());

  Eigen::Matrix3d R_base_tool;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      R_base_tool(r, c) = ee.M(r, c);
    }
  }
  const Eigen::Vector3d f_base = R_base_tool * f_ft;

  // --- 4. First-order low-pass filter ---------------------------------------
  if (params_.wrench_filter.cutoff_hz > 0.0) {
    double alpha = dt * kTwoPi * params_.wrench_filter.cutoff_hz;
    alpha = std::min(1.0, std::max(0.0, alpha));
    force_filt_ += alpha * (f_base - force_filt_);
  } else {
    force_filt_ = f_base;
  }

  // --- 5. Deadband (soft: subtract the deadband threshold) -------------------
  Eigen::Vector3d f_cmd = force_filt_;
  for (int i = 0; i < 3; ++i) {
    const double db = params_.wrench_filter.force_deadband[static_cast<std::size_t>(i)];
    if (std::abs(f_cmd[i]) <= db) {
      f_cmd[i] = 0.0;
    } else {
      f_cmd[i] -= std::copysign(db, f_cmd[i]);
    }
  }

  // --- 6. Admittance law: M·a + D(f)·v + K·(x - x_ref) = f -------------------
  const Eigen::Vector3d M(
    params_.admittance.mass[0], params_.admittance.mass[1], params_.admittance.mass[2]);
  const Eigen::Vector3d D_nom(
    params_.admittance.damping[0], params_.admittance.damping[1], params_.admittance.damping[2]);
  const Eigen::Vector3d K(
    params_.admittance.stiffness[0], params_.admittance.stiffness[1], params_.admittance.stiffness[2]);

  Eigen::Vector3d D_eff = D_nom;
  if (params_.adaptive_damping.enable) {
    const double f_norm = f_cmd.norm();
    const double d_add = params_.adaptive_damping.k_force * f_norm;
    const double lo = params_.adaptive_damping.d_min;
    const double hi = params_.adaptive_damping.d_max;
    for (int i = 0; i < 3; ++i) {
      D_eff[i] = std::clamp(D_nom[i] + d_add, lo, hi);
    }
  }

  const Eigen::Vector3d spring = K.cwiseProduct(cart_pos_ - cart_pos_ref_);
  const Eigen::Vector3d damping = D_eff.cwiseProduct(cart_vel_);
  const Eigen::Vector3d a_cart = (f_cmd - damping - spring).cwiseQuotient(M);

  cart_vel_ += a_cart * dt;

  // --- 7. Cap Cartesian linear velocity magnitude ----------------------------
  const double v_cap = params_.limits.max_cartesian_linear_velocity;
  const double v_norm = cart_vel_.norm();
  if (v_norm > v_cap && v_norm > 1e-9) {
    cart_vel_ *= (v_cap / v_norm);
  }

  // Only accumulate position when stiffness is active (spring-backed admittance).
  if (K.squaredNorm() > 0.0) {
    cart_pos_ += cart_vel_ * dt;
  }

  // --- 8. Map to joint velocities via damped-least-squares J+ ----------------
  Eigen::MatrixXd J_trans(3, static_cast<Eigen::Index>(n_joints_));
  for (std::size_t j = 0; j < n_joints_; ++j) {
    J_trans(0, static_cast<Eigen::Index>(j)) = jac_kdl_(0, static_cast<unsigned int>(j));
    J_trans(1, static_cast<Eigen::Index>(j)) = jac_kdl_(1, static_cast<unsigned int>(j));
    J_trans(2, static_cast<Eigen::Index>(j)) = jac_kdl_(2, static_cast<unsigned int>(j));
  }
  const Eigen::MatrixXd Jp = dampedPseudoInverse(J_trans, params_.limits.jacobian_damping);
  Eigen::VectorXd qd = Jp * cart_vel_;

  // --- 9. Per-joint clamp + write -------------------------------------------
  const double qd_cap = params_.limits.max_joint_velocity;
  for (std::size_t i = 0; i < n_joints_; ++i) {
    double v = qd[static_cast<Eigen::Index>(i)];
    v = std::clamp(v, -qd_cap, qd_cap);
    command_interfaces_[i].set_value(v);
  }

  // --- 10. Publish diagnostics (non-blocking) --------------------------------
  if (pose_pub_rt_ && pose_pub_rt_->trylock()) {
    auto & msg = pose_pub_rt_->msg_;
    msg.header.stamp = time;
    msg.header.frame_id = params_.base_link;
    msg.pose.position.x = ee.p.x();
    msg.pose.position.y = ee.p.y();
    msg.pose.position.z = ee.p.z();
    double qx, qy, qz, qw;
    ee.M.GetQuaternion(qx, qy, qz, qw);
    msg.pose.orientation.x = qx;
    msg.pose.orientation.y = qy;
    msg.pose.orientation.z = qz;
    msg.pose.orientation.w = qw;
    pose_pub_rt_->unlockAndPublish();
  }

  if (wrench_filt_pub_rt_ && wrench_filt_pub_rt_->trylock()) {
    auto & msg = wrench_filt_pub_rt_->msg_;
    msg.header.stamp = time;
    msg.header.frame_id = params_.base_link;
    msg.wrench.force.x = force_filt_.x();
    msg.wrench.force.y = force_filt_.y();
    msg.wrench.force.z = force_filt_.z();
    msg.wrench.torque.x = 0.0;
    msg.wrench.torque.y = 0.0;
    msg.wrench.torque.z = 0.0;
    wrench_filt_pub_rt_->unlockAndPublish();
  }

  return controller_interface::return_type::OK;
}

// ----------------------------------------------------------------------------
// Helpers
// ----------------------------------------------------------------------------

bool CartesianAdmittanceController::buildKinematicsFromUrdf(
  const std::string & urdf, std::string & err_out)
{
  urdf::Model model;
  if (!model.initString(urdf)) {
    err_out = "urdf::Model::initString failed";
    return false;
  }
  KDL::Tree tree;
  if (!kdl_parser::treeFromUrdfModel(model, tree)) {
    err_out = "kdl_parser::treeFromUrdfModel failed";
    return false;
  }
  if (!tree.getChain(params_.base_link, params_.tip_link, kdl_chain_)) {
    err_out = "KDL::Tree::getChain failed from '" + params_.base_link +
      "' to '" + params_.tip_link + "'";
    return false;
  }
  return true;
}

Eigen::MatrixXd CartesianAdmittanceController::dampedPseudoInverse(
  const Eigen::MatrixXd & J, double lambda) const
{
  // J+ = J^T (J J^T + lambda^2 I)^-1   — damped-least-squares
  const Eigen::Index m = J.rows();
  const Eigen::MatrixXd JJt = J * J.transpose() +
    (lambda * lambda) * Eigen::MatrixXd::Identity(m, m);
  return J.transpose() * JJt.inverse();
}

}  // namespace nishanth_cartesian_admittance_controller

PLUGINLIB_EXPORT_CLASS(
  nishanth_cartesian_admittance_controller::CartesianAdmittanceController,
  controller_interface::ControllerInterface)
