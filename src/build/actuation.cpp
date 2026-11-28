// Build functions of the built-in actuations.
#include <crocoddyl/multibody/actuations/floating-base.hpp>
#include <crocoddyl/multibody/actuations/full.hpp>

#include "crocoddyl-toml/actuation/floating_base.hpp"
#include "crocoddyl-toml/actuation/full.hpp"

namespace crocoddyl_toml {

std::shared_ptr<crocoddyl::ActuationModelAbstract> build(
    const FullActuationSpec&, const ActuationArgs& args, const Where&) {
  return std::make_shared<crocoddyl::ActuationModelFull>(args.context.state);
}

/// crocoddyl takes the joint named "root_joint" as the floating base, and
/// without one silently actuates every joint.
std::shared_ptr<crocoddyl::ActuationModelAbstract> build(
    const FloatingBaseActuationSpec&, const ActuationArgs& args,
    const Where& where) {
  if (!args.context.state->get_pinocchio()->existJointName("root_joint")) {
    where.fail(
        "the robot model has no floating base (a joint named \"root_joint\")");
  }
  return std::make_shared<crocoddyl::ActuationModelFloatingBase>(
      args.context.state);
}

}  // namespace crocoddyl_toml
