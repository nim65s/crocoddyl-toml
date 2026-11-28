// Build functions of the built-in residuals.
#include <crocoddyl/core/residuals/control.hpp>
#include <crocoddyl/multibody/residuals/control-gravity.hpp>
#include <crocoddyl/multibody/residuals/frame-placement.hpp>
#include <crocoddyl/multibody/residuals/frame-rotation.hpp>
#include <crocoddyl/multibody/residuals/frame-translation.hpp>
#include <crocoddyl/multibody/residuals/frame-velocity.hpp>
#include <crocoddyl/multibody/residuals/state.hpp>

#include "crocoddyl-toml/residual/control.hpp"
#include "crocoddyl-toml/residual/control_grav.hpp"
#include "crocoddyl-toml/residual/frame_placement.hpp"
#include "crocoddyl-toml/residual/frame_rotation.hpp"
#include "crocoddyl-toml/residual/frame_translation.hpp"
#include "crocoddyl-toml/residual/frame_velocity.hpp"
#include "crocoddyl-toml/residual/state.hpp"

namespace crocoddyl_toml {

namespace {

pinocchio::ReferenceFrame reference_frame(const std::string& name) {
  if (name == "local") return pinocchio::LOCAL;
  if (name == "local_world_aligned") return pinocchio::LOCAL_WORLD_ALIGNED;
  return pinocchio::WORLD;  // the schema allows no other value
}

}  // namespace

std::shared_ptr<crocoddyl::ResidualModelAbstract> build(
    const StateResidualSpec& spec, const ResidualArgs& args,
    const Where& where) {
  const auto& state = args.context.state;
  const Eigen::VectorXd xref =
      spec.xref
          ? where.sized("xref", *spec.xref, state->get_nx(), "nx of the state")
          : state->zero();
  return std::make_shared<crocoddyl::ResidualModelState>(state, xref, args.nu);
}

std::shared_ptr<crocoddyl::ResidualModelAbstract> build(
    const ControlResidualSpec& spec, const ResidualArgs& args,
    const Where& where) {
  const Eigen::VectorXd uref =
      spec.uref
          ? where.sized("uref", *spec.uref, args.nu, "nu of the actuation")
          : Eigen::VectorXd::Zero(static_cast<Eigen::Index>(args.nu));
  return std::make_shared<crocoddyl::ResidualModelControl>(args.context.state,
                                                           uref);
}

std::shared_ptr<crocoddyl::ResidualModelAbstract> build(
    const ControlGravResidualSpec&, const ResidualArgs& args, const Where&) {
  return std::make_shared<crocoddyl::ResidualModelControlGrav>(
      args.context.state, args.nu);
}

std::shared_ptr<crocoddyl::ResidualModelAbstract> build(
    const FramePlacementResidualSpec& spec, const ResidualArgs& args,
    const Where& where) {
  const auto& state = args.context.state;
  return std::make_shared<crocoddyl::ResidualModelFramePlacement>(
      state, frame_id(*state, spec.frame, where), spec.pose, args.nu);
}

std::shared_ptr<crocoddyl::ResidualModelAbstract> build(
    const FrameTranslationResidualSpec& spec, const ResidualArgs& args,
    const Where& where) {
  const auto& state = args.context.state;
  return std::make_shared<crocoddyl::ResidualModelFrameTranslation>(
      state, frame_id(*state, spec.frame, where), spec.translation, args.nu);
}

std::shared_ptr<crocoddyl::ResidualModelAbstract> build(
    const FrameRotationResidualSpec& spec, const ResidualArgs& args,
    const Where& where) {
  const auto& state = args.context.state;
  return std::make_shared<crocoddyl::ResidualModelFrameRotation>(
      state, frame_id(*state, spec.frame, where),
      spec.quaternion.toRotationMatrix(), args.nu);
}

std::shared_ptr<crocoddyl::ResidualModelAbstract> build(
    const FrameVelocityResidualSpec& spec, const ResidualArgs& args,
    const Where& where) {
  const auto& state = args.context.state;
  return std::make_shared<crocoddyl::ResidualModelFrameVelocity>(
      state, frame_id(*state, spec.frame, where), spec.twist,
      reference_frame(spec.reference_frame), args.nu);
}

}  // namespace crocoddyl_toml
