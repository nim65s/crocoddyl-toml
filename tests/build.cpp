// build_model and build_problem: errors, new objects on every call, and the
// problem's nodes.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "crocoddyl-toml/build.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <crocoddyl/multibody/actuations/full.hpp>
#include <set>
#include <string>

#include "crocoddyl-toml/document.hpp"
#include "robot.hpp"

using namespace crocoddyl_toml;

namespace {

const std::shared_ptr<crocoddyl::StateMultibody> kPanda = test::panda();
const BuildContext kContext{kPanda, nullptr, nullptr};

const std::string kHead =
    "format = 1\n"
    "[models.m]\n"
    "dynamics = { type = \"free_fwd\" }\n"
    "integrator = { type = \"euler\" }\n"
    "actuation = { type = \"full\" }\n";

/// The BuildError message of building model "m" of `text`, or "" if it
/// builds.
std::string error_of(const std::string& text,
                     const BuildContext& context = kContext) {
  const Document document = load_string(text, "test.toml");
  try {
    build_model(document, "m", context, 0.01);
  } catch (const BuildError& error) {
    return error.what();
  }
  return "";
}

std::shared_ptr<crocoddyl::DifferentialActionModelFreeFwdDynamics> dynamics(
    const std::shared_ptr<crocoddyl::ActionModelAbstract>& model) {
  auto euler =
      std::dynamic_pointer_cast<crocoddyl::IntegratedActionModelEuler>(model);
  REQUIRE(euler != nullptr);
  auto free_fwd = std::dynamic_pointer_cast<
      crocoddyl::DifferentialActionModelFreeFwdDynamics>(
      euler->get_differential());
  REQUIRE(free_fwd != nullptr);
  return free_fwd;
}

/// Every object of a model built from a file, with what it is.
std::vector<std::pair<std::string, const void*>> objects(
    const std::shared_ptr<crocoddyl::ActionModelAbstract>& model) {
  const auto free_fwd = dynamics(model);
  std::vector<std::pair<std::string, const void*>> out = {
      {"integrated model", model.get()},
      {"differential model", free_fwd.get()},
      {"actuation", free_fwd->get_actuation().get()},
      {"costs", free_fwd->get_costs().get()},
      {"constraints", free_fwd->get_constraints().get()},
  };
  for (const auto& [name, item] : free_fwd->get_costs()->get_costs()) {
    auto cost =
        std::dynamic_pointer_cast<crocoddyl::CostModelResidual>(item->cost);
    REQUIRE(cost != nullptr);
    out.emplace_back("cost " + name, cost.get());
    out.emplace_back("residual of " + name, cost->get_residual().get());
    out.emplace_back("activation of " + name, cost->get_activation().get());
  }
  for (const auto& [name, item] :
       free_fwd->get_constraints()->get_constraints()) {
    out.emplace_back("constraint " + name, item->constraint.get());
    out.emplace_back("residual of " + name,
                     item->constraint->get_residual().get());
  }
  return out;
}

}  // namespace

TEST_CASE("two build_model calls share no object") {
  const Document document =
      load_string(kHead +
                      "[models.m.costs.x]\nresidual = { type = \"state\" }\n"
                      "[models.m.costs.p]\nresidual = { type = "
                      "\"frame_placement\", frame = \"panda_hand\" }\n"
                      "activation = { type = \"weighted_quad\", weights = 2 }\n"
                      "[models.m.constraints.k]\nresidual = { type = "
                      "\"frame_translation\", frame = \"panda_hand\" }\n"
                      "[models.m.constraints.u]\ntype = \"control_limit\"\n",
                  "test.toml");
  // Both alive, so that the second cannot reuse the first's memory.
  const auto one = build_model(document, "m", kContext, 0.01);
  const auto two = build_model(document, "m", kContext, 0.01);
  const auto first = objects(one);
  const auto second = objects(two);
  REQUIRE(first.size() == 15);
  REQUIRE(second.size() == first.size());
  std::set<const void*> all;
  for (const auto& [what, pointer] : first) {
    CAPTURE(what);
    CHECK(pointer != nullptr);
    all.insert(pointer);
  }
  for (const auto& [what, pointer] : second) {
    CAPTURE(what);
    CHECK(all.count(pointer) == 0);
    all.insert(pointer);
  }
  CHECK(all.size() == 2 * first.size());
  // Only the context's objects are shared, by design.
  CHECK(dynamics(build_model(document, "m", kContext, 0.01))->get_state() ==
        kPanda);
}

TEST_CASE("an actuation from the context is shared, as given") {
  BuildContext context = kContext;
  context.actuation = std::make_shared<crocoddyl::ActuationModelFull>(kPanda);
  const Document document = load_string(
      "format = 1\n[models.m]\ndynamics = { type = \"free_fwd\" }\n"
      "integrator = { type = \"euler\" }\n",
      "test.toml");
  CHECK(dynamics(build_model(document, "m", context, 0.01))->get_actuation() ==
        context.actuation);
}

TEST_CASE("the actuation is given once: in the model or in the context") {
  BuildContext context = kContext;
  context.actuation = std::make_shared<crocoddyl::ActuationModelFull>(kPanda);
  CHECK(error_of(kHead, context) ==
        "test.toml:5:13: models.m.actuation: model \"m\" has an actuation, "
        "and so has BuildContext::actuation: give it in one place only");
  CHECK(error_of("format = 1\n[models.m]\ndynamics = { type = \"free_fwd\" }\n"
                 "integrator = { type = \"euler\" }\n") ==
        "test.toml: models.m.actuation: missing: give it in the model or in "
        "BuildContext::actuation");
}

TEST_CASE("robot-dependent sizes are checked when building") {
  CHECK(error_of(kHead +
                 "[models.m.costs.x]\n"
                 "residual = { type = \"state\", xref = [0, 0, 0] }\n") ==
        "test.toml:7:12: models.m.costs.x.residual.xref: expected 18 values "
        "(nx of the state), got 3");
  CHECK(error_of(kHead +
                 "[models.m.costs.u]\n"
                 "residual = { type = \"control\", uref = [0, 0] }\n") ==
        "test.toml:7:12: models.m.costs.u.residual.uref: expected 9 values "
        "(nu of the actuation), got 2");
  CHECK(error_of(kHead +
                 "[models.m.costs.p]\n"
                 "residual = { type = \"frame_placement\", frame = "
                 "\"panda_hand\" }\n"
                 "activation = { type = \"weighted_quad\", weights = [1, 2, "
                 "3] }\n") ==
        "test.toml:8:14: models.m.costs.p.activation.weights: expected 6 "
        "values (nr of frame_placement), got 3");
  CHECK(error_of(kHead +
                 "[models.m.constraints.k]\n"
                 "residual = { type = \"control\" }\nupper = [1, 2]\n") ==
        "test.toml:6:1: models.m.constraints.k.upper: expected 9 values (nr "
        "of control), got 2");
}

TEST_CASE("unknown frames are BuildErrors") {
  CHECK(error_of(kHead + "[models.m.costs.p]\n"
                         "residual = { type = \"frame_translation\", frame = "
                         "\"tool\" }\n") ==
        "test.toml:7:12: models.m.costs.p.residual.frame: no frame \"tool\" "
        "in the robot model \"panda\"");
  // In a constraint too.
  CHECK(error_of(kHead + "[models.m.constraints.k.residual]\n"
                         "type = \"frame_rotation\"\nframe = \"hand\"\n") ==
        "test.toml:6:1: models.m.constraints.k.residual.frame: no frame "
        "\"hand\" in the robot model \"panda\"");
}

TEST_CASE("floating_base needs a floating base") {
  CHECK(error_of("format = 1\n[models.m]\ndynamics = { type = \"free_fwd\" }\n"
                 "integrator = { type = \"euler\" }\n"
                 "actuation = { type = \"floating_base\" }\n") ==
        "test.toml:5:13: models.m.actuation: the robot model has no floating "
        "base (a joint named \"root_joint\")");
}

TEST_CASE("crocoddyl's own errors get the position") {
  CHECK(error_of(kHead + "[models.m.constraints.k]\n"
                         "residual = { type = \"control\" }\n"
                         "lower = 1\nupper = 0\n") ==
        "test.toml:6:1: models.m.constraints.k: Invalid argument: the upper "
        "bound is not equal to / higher than the lower bound.");
}

TEST_CASE("build_model: unknown model, no state, negative dt") {
  const Document document = load_string(kHead, "test.toml");
  CHECK_THROWS_WITH_AS(build_model(document, "x", kContext, 0.01),
                       "test.toml: models.x: no such model (models: m)",
                       BuildError);
  CHECK_THROWS_WITH_AS(build_model(document, "m", BuildContext{}, 0.01),
                       "test.toml: models.m: BuildContext::state is null",
                       BuildError);
  CHECK_THROWS_WITH_AS(
      build_model(document, "m", kContext, -0.01),
      "test.toml: models.m: the time step must be >= 0, got -0.010000",
      BuildError);
  // dt = 0 is a terminal node's.
  CHECK_NOTHROW(build_model(document, "m", kContext, 0.0));
}

TEST_CASE("build_problem: one model per node, with the node's dt") {
  const Document document = load_file(TEST_FILES_DIR "/goal.toml");
  const Eigen::VectorXd x0 = kPanda->zero();
  const auto problem = build_problem(document, kContext, x0);
  REQUIRE(problem->get_T() == 30);
  CHECK(problem->get_x0() == x0);
  std::set<const void*> models;
  for (std::size_t i = 0; i < problem->get_T(); ++i) {
    CAPTURE(i);
    const auto euler =
        std::dynamic_pointer_cast<crocoddyl::IntegratedActionModelEuler>(
            problem->get_runningModels()[i]);
    REQUIRE(euler != nullptr);
    CHECK(euler->get_dt() == (i < 20 ? 0.01 : 0.02));
    CHECK(dynamics(euler)->get_costs()->get_costs().size() == 3);
    models.insert(euler.get());
  }
  CHECK(models.size() == 30);
  const auto terminal =
      std::dynamic_pointer_cast<crocoddyl::IntegratedActionModelEuler>(
          problem->get_terminalModel());
  REQUIRE(terminal != nullptr);
  CHECK(terminal->get_dt() == 0.0);
  CHECK(dynamics(terminal)->get_costs()->get_costs().size() == 2);
  // It runs.
  CHECK(std::isfinite(problem->calc(
      std::vector<Eigen::VectorXd>(31, x0),
      std::vector<Eigen::VectorXd>(30, Eigen::VectorXd::Zero(9)))));
}

TEST_CASE("build_problem: no problem table, wrong x0") {
  const Document none = load_string(kHead, "test.toml");
  CHECK_THROWS_WITH_AS(
      build_problem(none, kContext, kPanda->zero()),
      "test.toml: problem: missing: build_problem needs [problem]", BuildError);
  const Document document = load_file(TEST_FILES_DIR "/goal.toml");
  CHECK_THROWS_WITH_AS(
      build_problem(document, kContext, Eigen::VectorXd::Zero(3)),
      (std::string(TEST_FILES_DIR) +
       "/goal.toml: problem: x0 has 3 values, expected 18 (nx of the state)")
          .c_str(),
      BuildError);
}
