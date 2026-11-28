// Every key of every built-in type: its default, a given value, and its
// errors.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include <cmath>
#include <limits>
#include <string>

#include "crocoddyl-toml/document.hpp"
#include "crocoddyl-toml/types.hpp"

using namespace crocoddyl_toml;

namespace {

const double kInf = std::numeric_limits<double>::infinity();

/// A file with model "m", plus `lines` (tables of model "m").
Document load(
    const std::string& lines,
    const std::string& model_keys = "integrator = { type = \"euler\" }\n") {
  return load_string(
      "format = 1\n"
      "[models.m]\n"
      "dynamics = { type = \"free_fwd\" }\n" +
          model_keys + lines,
      "test.toml");
}

/// The message of loading `lines`, or "" if it loads.
std::string error_of(const std::string& lines) {
  try {
    load(lines);
  } catch (const ParseError& error) {
    return error.what();
  }
  return "";
}

const ModelSpec& model(const Document& doc) { return doc.models.at("m"); }

/// The cost "c" of model "m", with residual `residual` and `more` keys.
CostSpec cost(const std::string& residual, const std::string& more = "") {
  const Document doc =
      load("[models.m.costs.c]\nresidual = " + residual + "\n" + more);
  return model(doc).costs.at("c");
}

template <class T>
T residual(const std::string& residual) {
  return cost(residual).residual.as<T>();
}

/// The constraint "k" of model "m", from its table's lines.
ConstraintSpec constraint(const std::string& lines) {
  const Document doc = load("[models.m.constraints.k]\n" + lines);
  return model(doc).constraints.at("k");
}

const Eigen::VectorXd& vector(const std::variant<double, Eigen::VectorXd>& v) {
  return std::get<Eigen::VectorXd>(v);
}

Eigen::VectorXd values(std::initializer_list<double> list) {
  Eigen::VectorXd v(static_cast<Eigen::Index>(list.size()));
  Eigen::Index i = 0;
  for (double x : list) v[i++] = x;
  return v;
}

}  // namespace

TEST_CASE("model: dynamics, integrator, actuation, costs, constraints") {
  const Document doc = load("");
  CHECK(model(doc).dynamics.type == "free_fwd");
  CHECK(model(doc).integrator.type == "euler");
  CHECK_FALSE(model(doc).actuation);
  CHECK(model(doc).costs.empty());
  CHECK(model(doc).constraints.empty());
  CHECK_THROWS_WITH_AS(
      load_string("format = 1\n[models.m]\nintegrator = { type = \"euler\" }\n",
                  "test.toml"),
      "test.toml:2:1: models.m.dynamics: missing mandatory key", ParseError);
  CHECK(error_of("[models.m.costs]\nc = 1\n") ==
        "test.toml:6:5: models.m.costs.c: expected a table, got an integer");
}

TEST_CASE("dynamics free_fwd") {
  CHECK_NOTHROW(model(load("")).dynamics.as<FreeFwdDynamicsSpec>());
  CHECK_THROWS_WITH_AS(
      load_string("format = 1\n[models.m]\nintegrator = { type = \"euler\" }\n"
                  "dynamics = { type = \"free_fwd\", x = 1 }\n",
                  "test.toml"),
      "test.toml:4:33: models.m.dynamics.x: unknown key (known keys: type)",
      ParseError);
}

TEST_CASE("integrator euler: with_cost_residual") {
  CHECK(
      model(load("")).integrator.as<EulerIntegratorSpec>().with_cost_residual);
  const Document doc = load(
      "", "integrator = { type = \"euler\", with_cost_residual = false }\n");
  CHECK_FALSE(
      model(doc).integrator.as<EulerIntegratorSpec>().with_cost_residual);
}

TEST_CASE("actuation full and floating_base") {
  const std::string integrator = "integrator = { type = \"euler\" }\n";
  for (const std::string type : {"full", "floating_base"}) {
    const Document doc =
        load("", integrator + "actuation = { type = \"" + type + "\" }\n");
    REQUIRE(model(doc).actuation);
    CHECK(model(doc).actuation->type == type);
  }
  CHECK_NOTHROW(
      model(load("", integrator + "actuation = { type = \"full\" }\n"))
          .actuation->as<FullActuationSpec>());
  CHECK_NOTHROW(
      model(load("", integrator + "actuation = { type = \"floating_base\" }\n"))
          .actuation->as<FloatingBaseActuationSpec>());
}

TEST_CASE("cost item: weight, active, residual, activation") {
  const CostSpec defaults = cost("{ type = \"state\" }");
  CHECK(defaults.weight == 1.0);
  CHECK(defaults.active);
  CHECK(defaults.residual.type == "state");
  CHECK(defaults.activation.type == "quad");
  CHECK_NOTHROW(defaults.activation.as<QuadActivationSpec>());

  const CostSpec given =
      cost("{ type = \"state\" }",
           "weight = 2.5\nactive = false\n"
           "activation = { type = \"weighted_quad\", weights = 2 }\n");
  CHECK(given.weight == 2.5);
  CHECK_FALSE(given.active);
  CHECK(given.activation.type == "weighted_quad");
  // An integer is a number.
  CHECK(cost("{ type = \"state\" }", "weight = 3\n").weight == 3.0);
}

TEST_CASE("cost item: weight >= 0") {
  CHECK(cost("{ type = \"state\" }", "weight = 0\n").weight == 0.0);
  CHECK(error_of("[models.m.costs.c]\nweight = -0.5\n"
                 "residual = { type = \"state\" }\n") ==
        "test.toml:6:10: models.m.costs.c.weight: expected a number >= 0, "
        "got -0.5");
  CHECK(error_of("[models.m.costs.c]\nweight = -inf\n"
                 "residual = { type = \"state\" }\n") ==
        "test.toml:6:10: models.m.costs.c.weight: expected a number >= 0, "
        "got -inf");
}

TEST_CASE("residual state: xref") {
  CHECK_FALSE(residual<StateResidualSpec>("{ type = \"state\" }").xref);
  const auto spec =
      residual<StateResidualSpec>("{ type = \"state\", xref = [1, 2.5, -3] }");
  REQUIRE(spec.xref);
  CHECK(*spec.xref == values({1, 2.5, -3}));
  CHECK(error_of("[models.m.costs.c]\n"
                 "residual = { type = \"state\", xref = [1, \"a\"] }\n") ==
        "test.toml:6:41: models.m.costs.c.residual.xref[1]: expected a "
        "number, got a string");
  CHECK(error_of("[models.m.costs.c]\n"
                 "residual = { type = \"state\", xref = 1.0 }\n") ==
        "test.toml:6:37: models.m.costs.c.residual.xref: expected an array, "
        "got a float");
}

TEST_CASE("residual control: uref") {
  CHECK_FALSE(residual<ControlResidualSpec>("{ type = \"control\" }").uref);
  const auto spec = residual<ControlResidualSpec>(
      "{ type = \"control\", uref = [0.5, -0.5] }");
  REQUIRE(spec.uref);
  CHECK(*spec.uref == values({0.5, -0.5}));
}

TEST_CASE("residual control_grav") {
  CHECK_NOTHROW(
      residual<ControlGravResidualSpec>("{ type = \"control_grav\" }"));
}

TEST_CASE("residual frame_placement: frame, pose") {
  const auto defaults = residual<FramePlacementResidualSpec>(
      "{ type = \"frame_placement\", frame = \"tool\" }");
  CHECK(defaults.frame == "tool");
  CHECK(defaults.pose.isIdentity());

  const auto given = residual<FramePlacementResidualSpec>(
      "{ type = \"frame_placement\", frame = \"tool\", pose = { translation = "
      "[0.1, 0.2, 0.3], quaternion = [0, 0, 1, 0] } }");
  CHECK(given.pose.translation().isApprox(Eigen::Vector3d(0.1, 0.2, 0.3)));
  // [x, y, z, w] = [0, 0, 1, 0]: half a turn about z.
  CHECK(given.pose.rotation().isApprox(
      Eigen::Vector3d(-1, -1, 1).asDiagonal().toDenseMatrix()));

  // Each part of a pose defaults to the identity.
  const auto translation = residual<FramePlacementResidualSpec>(
      "{ type = \"frame_placement\", frame = \"tool\", pose = { translation = "
      "[1, 2, 3] } }");
  CHECK(translation.pose.rotation().isIdentity());
  CHECK(translation.pose.translation() == Eigen::Vector3d(1, 2, 3));

  CHECK(error_of("[models.m.costs.c]\n"
                 "residual = { type = \"frame_placement\" }\n") ==
        "test.toml:6:12: models.m.costs.c.residual.frame: missing mandatory "
        "key");
  CHECK(error_of("[models.m.costs.c]\n"
                 "residual = { type = \"frame_placement\", frame = \"tool\", "
                 "pose = { rotation = [1, 0, 0, 0] } }\n") ==
        "test.toml:6:65: models.m.costs.c.residual.pose.rotation: unknown key "
        "(known keys: quaternion, translation)");
  CHECK(error_of("[models.m.costs.c]\n"
                 "residual = { type = \"frame_placement\", frame = \"tool\", "
                 "pose = { translation = [1, 2] } }\n") ==
        "test.toml:6:79: models.m.costs.c.residual.pose.translation: "
        "expected 3 values, got 2");
}

TEST_CASE("residual frame_translation: frame, translation") {
  const auto defaults = residual<FrameTranslationResidualSpec>(
      "{ type = \"frame_translation\", frame = \"tool\" }");
  CHECK(defaults.frame == "tool");
  CHECK(defaults.translation == Eigen::VectorXd::Zero(3));
  const auto given = residual<FrameTranslationResidualSpec>(
      "{ type = \"frame_translation\", frame = \"tool\", translation = [1, 2, "
      "3] }");
  CHECK(given.translation == values({1, 2, 3}));
  CHECK(error_of("[models.m.costs.c]\n"
                 "residual = { type = \"frame_translation\", frame = \"tool\", "
                 "translation = [1, 2, 3, 4] }\n") ==
        "test.toml:6:72: models.m.costs.c.residual.translation: expected 3 "
        "values, got 4");
}

TEST_CASE("residual frame_rotation: frame, quaternion") {
  const auto defaults = residual<FrameRotationResidualSpec>(
      "{ type = \"frame_rotation\", frame = \"tool\" }");
  CHECK(defaults.frame == "tool");
  CHECK(defaults.quaternion.isApprox(Eigen::Quaterniond::Identity()));

  // [x, y, z, w]: w is last.
  const auto given = residual<FrameRotationResidualSpec>(
      "{ type = \"frame_rotation\", frame = \"tool\", quaternion = [1, 0, 0, "
      "0] }");
  CHECK(given.quaternion.x() == 1.0);
  CHECK(given.quaternion.w() == 0.0);

  // A hand-written quaternion is normalized; a wrong one is an error.
  const auto rounded = residual<FrameRotationResidualSpec>(
      "{ type = \"frame_rotation\", frame = \"tool\", quaternion = [0, 0, "
      "0.7071, 0.7071] }");
  CHECK(rounded.quaternion.norm() == doctest::Approx(1.0).epsilon(1e-12));
  CHECK(error_of("[models.m.costs.c]\n"
                 "residual = { type = \"frame_rotation\", frame = \"tool\", "
                 "quaternion = [0, 0, 0, 2] }\n") ==
        "test.toml:6:68: models.m.costs.c.residual.quaternion: expected a "
        "unit quaternion [x, y, z, w], got norm 2.000000");
}

TEST_CASE("residual frame_velocity: frame, twist, reference_frame") {
  const auto defaults = residual<FrameVelocityResidualSpec>(
      "{ type = \"frame_velocity\", frame = \"tool\" }");
  CHECK(defaults.frame == "tool");
  CHECK(defaults.twist.isZero());
  CHECK(defaults.reference_frame == "world");

  // Linear part first.
  const auto given = residual<FrameVelocityResidualSpec>(
      "{ type = \"frame_velocity\", frame = \"tool\", twist = [1, 2, 3, 4, 5, "
      "6] }");
  CHECK(given.twist.linear() == Eigen::Vector3d(1, 2, 3));
  CHECK(given.twist.angular() == Eigen::Vector3d(4, 5, 6));

  for (const std::string frame : {"world", "local", "local_world_aligned"}) {
    CHECK(residual<FrameVelocityResidualSpec>(
              "{ type = \"frame_velocity\", frame = \"tool\", reference_frame "
              "= \"" +
              frame + "\" }")
              .reference_frame == frame);
  }
  CHECK(error_of("[models.m.costs.c]\n"
                 "residual = { type = \"frame_velocity\", frame = \"t\", "
                 "reference_frame = \"LOCAL\" }\n") ==
        "test.toml:6:70: models.m.costs.c.residual.reference_frame: expected "
        "one of \"world\", \"local\", \"local_world_aligned\", got \"LOCAL\"");
}

TEST_CASE("activation quad") {
  CHECK(cost("{ type = \"state\" }", "activation = { type = \"quad\" }\n")
            .activation.type == "quad");
}

TEST_CASE("activation weighted_quad: weights, a scalar or a vector") {
  const std::string residual = "{ type = \"state\" }";
  const auto scalar =
      cost(residual,
           "activation = { type = \"weighted_quad\", weights = 2.0 }\n")
          .activation.as<WeightedQuadActivationSpec>();
  CHECK(std::get<double>(scalar.weights) == 2.0);
  const auto array =
      cost(residual,
           "activation = { type = \"weighted_quad\", weights = [1, 2] }\n")
          .activation.as<WeightedQuadActivationSpec>();
  CHECK(vector(array.weights) == values({1, 2}));
  CHECK(error_of("[models.m.costs.c]\nresidual = " + residual +
                 "\nactivation = { type = \"weighted_quad\" }\n") ==
        "test.toml:7:14: models.m.costs.c.activation.weights: missing "
        "mandatory key");
  CHECK(error_of("[models.m.costs.c]\nresidual = " + residual +
                 "\nactivation = { type = \"weighted_quad\", weights = "
                 "\"1\" }\n") ==
        "test.toml:7:50: models.m.costs.c.activation.weights: expected a "
        "number or an array of numbers, got a string");
}

TEST_CASE("activation weighted_quad: weights >= 0, scalar or each item") {
  const std::string head =
      "[models.m.costs.c]\nresidual = { type = \"state\" }\n"
      "activation = { type = \"weighted_quad\", weights = ";
  CHECK(error_of(head + "-1 }\n") ==
        "test.toml:7:50: models.m.costs.c.activation.weights: expected a "
        "number >= 0, got -1");
  CHECK(error_of(head + "[1, 0, -2] }\n") ==
        "test.toml:7:57: models.m.costs.c.activation.weights[2]: expected a "
        "number >= 0, got -2");
  const auto zero = cost("{ type = \"state\" }",
                         "activation = { type = \"weighted_quad\", weights = "
                         "[0, inf] }\n")
                        .activation.as<WeightedQuadActivationSpec>();
  CHECK(vector(zero.weights) == values({0, kInf}));
}

TEST_CASE("constraint item: active, and the residual type by default") {
  const ConstraintSpec defaults =
      constraint("residual = { type = \"state\" }\n");
  CHECK(defaults.active);
  CHECK(defaults.constraint.type == "residual");
  CHECK(
      constraint("residual = { type = \"state\" }\nactive = false\n").active ==
      false);
  CHECK(error_of("[models.m.constraints.k]\nresidual = { type = \"state\" }\n"
                 "x = 1\n") ==
        "test.toml:7:1: models.m.constraints.k.x: unknown key (known keys: "
        "active, lower, residual, terminal, type, upper)");
  CHECK(error_of("[models.m.constraints.k]\ntype = \"bounds\"\n") ==
        "test.toml:6:8: models.m.constraints.k.type: unknown constraint type "
        "\"bounds\" (known: control_limit, residual)");
}

TEST_CASE("constraint residual: residual, lower, upper, terminal") {
  const auto defaults =
      constraint("residual = { type = \"frame_translation\", frame = \"t\" }\n")
          .constraint.as<ResidualConstraintSpec>();
  CHECK(defaults.residual.type == "frame_translation");
  CHECK(std::get<double>(defaults.lower) == -kInf);
  CHECK(std::get<double>(defaults.upper) == kInf);
  CHECK(defaults.terminal);

  const auto given = constraint(
                         "type = \"residual\"\n"
                         "residual = { type = \"state\" }\n"
                         "lower = -1\nupper = [1, inf]\nterminal = false\n")
                         .constraint.as<ResidualConstraintSpec>();
  CHECK(std::get<double>(given.lower) == -1.0);
  CHECK(vector(given.upper) == values({1, kInf}));
  CHECK_FALSE(given.terminal);
  CHECK(error_of("[models.m.constraints.k]\nlower = 0\n") ==
        "test.toml:5:1: models.m.constraints.k.residual: missing mandatory "
        "key");
}

TEST_CASE("constraint control_limit") {
  const ConstraintSpec spec =
      constraint("type = \"control_limit\"\nactive = false\n");
  CHECK(spec.constraint.type == "control_limit");
  CHECK_FALSE(spec.active);
  CHECK_NOTHROW(spec.constraint.as<ControlLimitConstraintSpec>());
  CHECK(error_of("[models.m.constraints.k]\ntype = \"control_limit\"\n"
                 "lower = 0\n") ==
        "test.toml:7:1: models.m.constraints.k.lower: unknown key (known "
        "keys: active, type)");
}

TEST_CASE("nan is rejected wherever a number is expected; inf is not") {
  const std::string c = "[models.m.costs.c]\n";
  const std::string state = "residual = { type = \"state\" }\n";
  // A number, an item of a vector, a broadcast scalar.
  CHECK(error_of(c + "weight = nan\n" + state) ==
        "test.toml:6:10: models.m.costs.c.weight: expected a number, got nan");
  CHECK(error_of(c + "residual = { type = \"state\", xref = [1, -nan] }\n") ==
        "test.toml:6:41: models.m.costs.c.residual.xref[1]: expected a "
        "number, got nan");
  CHECK(
      error_of(c + state +
               "activation = { type = \"weighted_quad\", weights = nan }\n") ==
      "test.toml:7:50: models.m.costs.c.activation.weights: expected a "
      "number, got nan");
  // A quaternion, a pose, a twist.
  CHECK(error_of(c + "residual = { type = \"frame_rotation\", frame = \"t\", "
                     "quaternion = [0, 0, 0, nan] }\n") ==
        "test.toml:6:75: models.m.costs.c.residual.quaternion[3]: expected a "
        "number, got nan");
  CHECK(error_of(c + "residual = { type = \"frame_placement\", frame = \"t\", "
                     "pose = { translation = [nan, 0, 0] } }\n") ==
        "test.toml:6:77: models.m.costs.c.residual.pose.translation[0]: "
        "expected a number, got nan");
  CHECK(error_of(c + "residual = { type = \"frame_velocity\", frame = \"t\", "
                     "twist = [0, 0, 0, 0, 0, nan] }\n") ==
        "test.toml:6:76: models.m.costs.c.residual.twist[5]: expected a "
        "number, got nan");
  // Bounds and the time step.
  CHECK(error_of("[models.m.constraints.k]\n" + state + "upper = nan\n") ==
        "test.toml:7:9: models.m.constraints.k.upper: expected a number, got "
        "nan");
  CHECK(error_of("[problem]\nnodes = [{ model = \"m\", count = 1, dt = nan }]\n"
                 "terminal = \"m\"\n") ==
        "test.toml:6:41: problem.nodes[0].dt: expected a number, got nan");

  const auto bounds = constraint(state + "lower = -inf\nupper = [inf, 1]\n")
                          .constraint.as<ResidualConstraintSpec>();
  CHECK(std::get<double>(bounds.lower) == -kInf);
  CHECK(vector(bounds.upper) == values({kInf, 1}));
}

TEST_CASE("every key of every type, from one file") {
  const Document doc = load_file(TEST_FILES_DIR "/all_keys.toml");
  const ModelSpec& m = doc.models.at("m");
  CHECK_FALSE(m.integrator.as<EulerIntegratorSpec>().with_cost_residual);
  CHECK(m.actuation->type == "floating_base");
  CHECK(m.costs.size() == 7);
  CHECK(m.costs.at("velocity")
            .residual.as<FrameVelocityResidualSpec>()
            .reference_frame == "local_world_aligned");
  CHECK(m.constraints.size() == 2);
  CHECK_FALSE(m.constraints.at("bounds").active);
}
