// Copyright 2026 Nishanth Sundaran
// Licensed under the Apache License, Version 2.0

#ifndef NISHANTH_CARTESIAN_ADMITTANCE_CONTROLLER__NISHANTH_CARTESIAN_ADMITTANCE_CONTROLLER_HPP_
#define NISHANTH_CARTESIAN_ADMITTANCE_CONTROLLER__NISHANTH_CARTESIAN_ADMITTANCE_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.hpp"

#include <Eigen/Dense>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jntarray.hpp>

// Generated parameter library header
#include "nishanth_cartesian_admittance_controller/nishanth_cartesian_admittance_controller_parameters.hpp"

namespace nishanth_cartesian_admittance_controller
{

/**
 * Cartesian admittance controller with force-adaptive variable damping.
 *
 *   M * a_cart + D(||f||) * v_cart + K * (x - x_ref) = f_ext
 *
 * Output: joint velocities via damped-least-squares Jacobian pseudo-inverse.
 * Real-time safe in update(): no allocations, no locks on the hot path.
 */
class CartesianAdmittanceController : public controller_interface::ControllerInterface
{
public:
  CartesianAdmittanceController();

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

private:
  // ---- parameter handling -----------------------------------------------------
  std::shared_ptr<ParamListener> param_listener_;
  Params params_;

  // ---- kinematics -------------------------------------------------------------
  KDL::Chain kdl_chain_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
  KDL::JntArray q_kdl_;
  KDL::Jacobian jac_kdl_;
  std::size_t n_joints_{0};

  // ---- cached state interface indexes (one-shot lookup at activate) ----------
  std::vector<std::size_t> joint_pos_state_idx_;
  std::vector<std::size_t> joint_vel_state_idx_;
  std::array<std::size_t, 6> ft_state_idx_{};  // fx, fy, fz, tx, ty, tz

  // ---- admittance integrator state (Cartesian, base frame) -------------------
  Eigen::Vector3d cart_vel_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d cart_pos_{Eigen::Vector3d::Zero()};         // integrated (when K != 0)
  Eigen::Vector3d cart_pos_ref_{Eigen::Vector3d::Zero()};     // captured at activate

  // ---- wrench LPF state (filtered force in base frame) -----------------------
  Eigen::Vector3d force_filt_{Eigen::Vector3d::Zero()};

  // ---- publishers (realtime-safe) --------------------------------------------
  using PosePubRT = realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>;
  using WrenchPubRT = realtime_tools::RealtimePublisher<geometry_msgs::msg::WrenchStamped>;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_filt_pub_;
  std::unique_ptr<PosePubRT> pose_pub_rt_;
  std::unique_ptr<WrenchPubRT> wrench_filt_pub_rt_;

  // ---- helpers ---------------------------------------------------------------
  bool buildKinematicsFromUrdf(const std::string & urdf, std::string & err_out);
  Eigen::MatrixXd dampedPseudoInverse(const Eigen::MatrixXd & J, double lambda) const;
};

}  // namespace nishanth_cartesian_admittance_controller

#endif  // NISHANTH_CARTESIAN_ADMITTANCE_CONTROLLER__NISHANTH_CARTESIAN_ADMITTANCE_CONTROLLER_HPP_
