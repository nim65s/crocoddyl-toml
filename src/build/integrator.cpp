// Build functions of the built-in integrators.
#include <crocoddyl/core/integrator/euler.hpp>

#include "crocoddyl-toml/integrator/euler.hpp"

namespace crocoddyl_toml {

std::shared_ptr<crocoddyl::ActionModelAbstract> build(
    const EulerIntegratorSpec& spec, const IntegratorArgs& args, const Where&) {
  return std::make_shared<crocoddyl::IntegratedActionModelEuler>(
      args.dynamics, args.dt, spec.with_cost_residual);
}

}  // namespace crocoddyl_toml
