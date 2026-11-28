#include "crocoddyl-toml/build.hpp"

#include <cmath>
#include <crocoddyl/core/action-base.hpp>
#include <crocoddyl/core/activation-base.hpp>
#include <crocoddyl/core/actuation-base.hpp>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/core/diff-action-base.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/core/residual-base.hpp>
#include <crocoddyl/core/utils/exception.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
#include <sstream>

#include "crocoddyl-toml/detail/parse.hpp"
#include "crocoddyl-toml/document.hpp"

namespace crocoddyl_toml {

namespace {

/// "file:line:col: path: message", or "file: path: message" without a
/// position.
std::string located(const std::filesystem::path& source,
                    const toml::source_position& position, const KeyPath& path,
                    std::string_view message) {
  std::ostringstream out;
  out << source.string();
  if (position.line != 0) out << ':' << position.line << ':' << position.column;
  out << ": ";
  if (!path.str().empty()) out << path.str() << ": ";
  out << message;
  return out.str();
}

[[noreturn]] void fail(const std::filesystem::path& source, const KeyPath& path,
                       std::string_view message) {
  throw BuildError(located(source, {}, path, message));
}

/// Builds `spec` with the build function registered for its type. Other
/// exceptions than BuildError (crocoddyl's own checks) get the position.
template <class Model, class Args>
std::shared_ptr<Model> build_typed(std::string_view family,
                                   const TypedSpec& spec, const Args& args,
                                   const std::filesystem::path& source) {
  const Where where(source, spec);
  const auto& build = std::any_cast<const detail::BuildFunction<Model, Args>&>(
      detail::find_build(family, spec.type));
  std::shared_ptr<Model> model;
  try {
    model = build(spec.spec, args, where);
  } catch (const BuildError&) {
    throw;
  } catch (const crocoddyl::Exception& error) {
    where.fail(error.getMessage());  // what() adds crocoddyl's source lines
  } catch (const std::exception& error) {
    where.fail(error.what());
  }
  if (model == nullptr) where.fail("the build function returned nullptr");
  return model;
}

/// The actuation of model `name`: its own or the context's, not both.
std::shared_ptr<crocoddyl::ActuationModelAbstract> actuation_of(
    const Document& document, std::string_view name, const ModelSpec& spec,
    const KeyPath& path, const BuildContext& context) {
  if (spec.actuation && context.actuation) {
    Where(document.source, *spec.actuation)
        .fail("model \"" + std::string(name) +
              "\" has an actuation, and so has BuildContext::actuation: give "
              "it in one place only");
  }
  if (context.actuation) return context.actuation;
  if (!spec.actuation) {
    fail(document.source, path / "actuation",
         "missing: give it in the model or in BuildContext::actuation");
  }
  return build_typed<crocoddyl::ActuationModelAbstract>(
      "actuation", *spec.actuation, ActuationArgs{context}, document.source);
}

}  // namespace

Where::Where(std::filesystem::path source, KeyPath path,
             toml::source_position position)
    : source_(std::move(source)), path_(std::move(path)), position_(position) {}

Where::Where(std::filesystem::path source, const TypedSpec& spec)
    : Where(std::move(source), spec.path, spec.position) {}

void Where::fail(std::string_view message) const {
  throw BuildError(located(source_, position_, path_, message));
}

void Where::fail(std::string_view key, std::string_view message) const {
  throw BuildError(located(source_, position_, path_ / key, message));
}

Eigen::VectorXd Where::sized(std::string_view key,
                             const std::variant<double, Eigen::VectorXd>& value,
                             std::size_t size,
                             std::string_view size_name) const {
  if (const double* scalar = std::get_if<double>(&value)) {
    return Eigen::VectorXd::Constant(static_cast<Eigen::Index>(size), *scalar);
  }
  return sized(key, std::get<Eigen::VectorXd>(value), size, size_name);
}

Eigen::VectorXd Where::sized(std::string_view key, const Eigen::VectorXd& value,
                             std::size_t size,
                             std::string_view size_name) const {
  if (static_cast<std::size_t>(value.size()) != size) {
    fail(key, "expected " + std::to_string(size) + " values (" +
                  std::string(size_name) + "), got " +
                  std::to_string(value.size()));
  }
  return value;
}

std::size_t frame_id(const crocoddyl::StateMultibody& state,
                     const std::string& name, const Where& where,
                     std::string_view key) {
  const pinocchio::Model& model = *state.get_pinocchio();
  if (!model.existFrame(name)) {
    where.fail(key, "no frame \"" + name + "\" in the robot model \"" +
                        model.name + "\"");
  }
  return model.getFrameId(name);
}

std::shared_ptr<crocoddyl::ResidualModelAbstract> build_residual(
    const TypedSpec& residual, const ResidualArgs& args,
    const std::filesystem::path& source) {
  return build_typed<crocoddyl::ResidualModelAbstract>("residual", residual,
                                                       args, source);
}

std::shared_ptr<crocoddyl::ActionModelAbstract> build_model(
    const Document& document, std::string_view model,
    const BuildContext& context, double dt) {
  const KeyPath path = KeyPath() / "models" / model;
  const auto found = document.models.find(model);
  if (found == document.models.end()) {
    std::string models;
    for (const auto& item : document.models) {
      models += (models.empty() ? "" : ", ") + item.first;
    }
    fail(document.source, path,
         "no such model (models: " + (models.empty() ? "none" : models) + ")");
  }
  if (context.state == nullptr) {
    fail(document.source, path, "BuildContext::state is null");
  }
  if (!(dt >= 0.0)) {
    fail(document.source, path,
         "the time step must be >= 0, got " + std::to_string(dt));
  }
  const ModelSpec& spec = found->second;
  const std::filesystem::path& source = document.source;
  const auto& state = context.state;

  const auto actuation = actuation_of(document, model, spec, path, context);
  const std::size_t nu = actuation->get_nu();
  auto costs = std::make_shared<crocoddyl::CostModelSum>(state, nu);
  for (const auto& [name, cost] : spec.costs) {
    auto residual = build_residual(cost.residual, {context, nu}, source);
    auto activation = build_typed<crocoddyl::ActivationModelAbstract>(
        "activation", cost.activation,
        ActivationArgs{residual->get_nr(), cost.residual.type}, source);
    costs->addCost(name,
                   std::make_shared<crocoddyl::CostModelResidual>(
                       state, std::move(activation), std::move(residual)),
                   cost.weight, cost.active);
  }
  std::shared_ptr<crocoddyl::ConstraintModelManager> constraints;
  if (!spec.constraints.empty()) {
    constraints =
        std::make_shared<crocoddyl::ConstraintModelManager>(state, nu);
    for (const auto& [name, constraint] : spec.constraints) {
      constraints->addConstraint(
          name,
          build_typed<crocoddyl::ConstraintModelAbstract>(
              "constraint", constraint.constraint, ConstraintArgs{context, nu},
              source),
          constraint.active);
    }
  }
  auto dynamics = build_typed<crocoddyl::DifferentialActionModelAbstract>(
      "dynamics", spec.dynamics,
      DynamicsArgs{context, actuation, std::move(costs),
                   std::move(constraints)},
      source);
  return build_typed<crocoddyl::ActionModelAbstract>(
      "integrator", spec.integrator, IntegratorArgs{std::move(dynamics), dt},
      source);
}

std::shared_ptr<crocoddyl::ShootingProblem> build_problem(
    const Document& document, const BuildContext& context,
    const Eigen::VectorXd& x0) {
  const KeyPath path = KeyPath() / "problem";
  if (!document.problem) {
    fail(document.source, path, "missing: build_problem needs [problem]");
  }
  if (context.state == nullptr) {
    fail(document.source, path, "BuildContext::state is null");
  }
  const std::size_t nx = context.state->get_nx();
  if (static_cast<std::size_t>(x0.size()) != nx) {
    fail(document.source, path,
         "x0 has " + std::to_string(x0.size()) + " values, expected " +
             std::to_string(nx) + " (nx of the state)");
  }
  std::vector<std::shared_ptr<crocoddyl::ActionModelAbstract>> running;
  for (const ProblemNodeSpec& node : document.problem->nodes) {
    for (int i = 0; i < node.count; ++i) {
      running.push_back(build_model(document, node.model, context, node.dt));
    }
  }
  return std::make_shared<crocoddyl::ShootingProblem>(
      x0, running,
      build_model(document, document.problem->terminal, context, 0.0));
}

}  // namespace crocoddyl_toml
