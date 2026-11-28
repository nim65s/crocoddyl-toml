// Build functions of the built-in activations.
#include <crocoddyl/core/activations/quadratic.hpp>
#include <crocoddyl/core/activations/weighted-quadratic.hpp>

#include "crocoddyl-toml/activation/quad.hpp"
#include "crocoddyl-toml/activation/weighted_quad.hpp"

namespace crocoddyl_toml {

std::shared_ptr<crocoddyl::ActivationModelAbstract> build(
    const QuadActivationSpec&, const ActivationArgs& args, const Where&) {
  return std::make_shared<crocoddyl::ActivationModelQuad>(args.nr);
}

std::shared_ptr<crocoddyl::ActivationModelAbstract> build(
    const WeightedQuadActivationSpec& spec, const ActivationArgs& args,
    const Where& where) {
  return std::make_shared<crocoddyl::ActivationModelWeightedQuad>(where.sized(
      "weights", spec.weights, args.nr, "nr of " + std::string(args.residual)));
}

}  // namespace crocoddyl_toml
