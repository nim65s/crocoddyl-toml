// Build functions of the built-in constraints.
#include <crocoddyl/core/constraints/residual.hpp>
#include <crocoddyl/core/residuals/control.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>

#include "crocoddyl-toml/constraint/control_limit.hpp"
#include "crocoddyl-toml/constraint/residual.hpp"

namespace crocoddyl_toml {

std::shared_ptr<crocoddyl::ConstraintModelAbstract> build(
    const ResidualConstraintSpec& spec, const ConstraintArgs& args,
    const Where& where) {
  auto residual =
      build_residual(spec.residual, {args.context, args.nu}, where.source());
  const std::string nr = "nr of " + spec.residual.type;
  const std::size_t size = residual->get_nr();
  return std::make_shared<crocoddyl::ConstraintModelResidual>(
      args.context.state, std::move(residual),
      where.sized("lower", spec.lower, size, nr),
      where.sized("upper", spec.upper, size, nr), spec.terminal);
}

/// -effortLimit <= u <= effortLimit, as Python's ConstraintModelControlLimit.
/// The last nu joint velocities are the actuated ones (a floating base
/// comes first). Not on the terminal node (T_act = false): it has no control,
/// so the rows would only add r = 0 to the solver.
std::shared_ptr<crocoddyl::ConstraintModelAbstract> build(
    const ControlLimitConstraintSpec&, const ConstraintArgs& args,
    const Where& where) {
  const auto& state = args.context.state;
  const Eigen::VectorXd& effort = state->get_pinocchio()->effortLimit;
  const auto nu = static_cast<Eigen::Index>(args.nu);
  if (nu > effort.size()) {
    where.fail("the actuation has " + std::to_string(nu) +
               " controls, the robot model's effortLimit only " +
               std::to_string(effort.size()));
  }
  const Eigen::VectorXd limit = effort.tail(nu);
  return std::make_shared<crocoddyl::ConstraintModelResidual>(
      state, std::make_shared<crocoddyl::ResidualModelControl>(state, args.nu),
      -limit, limit, false);
}

}  // namespace crocoddyl_toml
