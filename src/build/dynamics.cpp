// Build functions of the built-in dynamics.
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>

#include "crocoddyl-toml/dynamics/free_fwd.hpp"

namespace crocoddyl_toml {

std::shared_ptr<crocoddyl::DifferentialActionModelAbstract> build(
    const FreeFwdDynamicsSpec&, const DynamicsArgs& args, const Where&) {
  return std::make_shared<crocoddyl::DifferentialActionModelFreeFwdDynamics>(
      args.context.state, args.actuation, args.costs, args.constraints);
}

}  // namespace crocoddyl_toml
