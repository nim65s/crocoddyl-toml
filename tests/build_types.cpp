// Each built-in type, built from TOML, against the same model built directly
// with crocoddyl: same calc and calcDiff on random states and controls.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include <algorithm>
#include <crocoddyl/core/activations/quadratic.hpp>
#include <crocoddyl/core/activations/weighted-quadratic.hpp>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/constraints/residual.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/residuals/control.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <crocoddyl/multibody/actuations/full.hpp>
#include <crocoddyl/multibody/residuals/control-gravity.hpp>
#include <crocoddyl/multibody/residuals/frame-placement.hpp>
#include <crocoddyl/multibody/residuals/frame-rotation.hpp>
#include <crocoddyl/multibody/residuals/frame-translation.hpp>
#include <crocoddyl/multibody/residuals/frame-velocity.hpp>
#include <crocoddyl/multibody/residuals/state.hpp>
#include <limits>
#include <string>

#include "crocoddyl-toml/build.hpp"
#include "crocoddyl-toml/document.hpp"
#include "robot.hpp"

using namespace crocoddyl_toml;
using crocoddyl::ActionModelAbstract;

namespace {

constexpr double kDt = 0.01;
constexpr double kTolerance = 1e-12;
const double kInf = std::numeric_limits<double>::infinity();

const std::shared_ptr<crocoddyl::StateMultibody> kPanda = test::panda();

/// Model "m" of a file: free_fwd dynamics, euler integration and `lines`.
std::shared_ptr<ActionModelAbstract> from_toml(
    const std::string& lines, const BuildContext& context,
    const std::string& integrator = "{ type = \"euler\" }",
    const std::string& actuation = "actuation = { type = \"full\" }\n") {
  const Document document = load_string(
      "format = 1\n[models.m]\ndynamics = { type = \"free_fwd\" }\n"
      "integrator = " +
          integrator + "\n" + actuation + lines,
      "test.toml");
  return build_model(document, "m", context, kDt);
}

BuildContext context_of(std::shared_ptr<crocoddyl::StateMultibody> state) {
  return BuildContext{std::move(state), nullptr, nullptr};
}

/// The same, by hand.
struct ByHand {
  explicit ByHand(
      std::shared_ptr<crocoddyl::StateMultibody> s,
      std::shared_ptr<crocoddyl::ActuationModelAbstract> a = nullptr)
      : state(std::move(s)),
        actuation(a ? std::move(a)
                    : std::make_shared<crocoddyl::ActuationModelFull>(state)),
        nu(actuation->get_nu()),
        costs(std::make_shared<crocoddyl::CostModelSum>(state, nu)) {}

  ByHand& cost(const std::string& name,
               std::shared_ptr<crocoddyl::ResidualModelAbstract> residual,
               double weight = 1.0,
               std::shared_ptr<crocoddyl::ActivationModelAbstract> activation =
                   nullptr) {
    if (activation == nullptr) {
      activation =
          std::make_shared<crocoddyl::ActivationModelQuad>(residual->get_nr());
    }
    costs->addCost(name,
                   std::make_shared<crocoddyl::CostModelResidual>(
                       state, activation, residual),
                   weight);
    return *this;
  }

  ByHand& constraint(const std::string& name,
                     std::shared_ptr<crocoddyl::ConstraintModelAbstract> c) {
    if (constraints == nullptr) {
      constraints =
          std::make_shared<crocoddyl::ConstraintModelManager>(state, nu);
    }
    constraints->addConstraint(name, std::move(c));
    return *this;
  }

  std::shared_ptr<ActionModelAbstract> model(bool with_cost_residual = true) {
    return std::make_shared<crocoddyl::IntegratedActionModelEuler>(
        std::make_shared<crocoddyl::DifferentialActionModelFreeFwdDynamics>(
            state, actuation, costs, constraints),
        kDt, with_cost_residual);
  }

  std::shared_ptr<crocoddyl::StateMultibody> state;
  std::shared_ptr<crocoddyl::ActuationModelAbstract> actuation;
  std::size_t nu;
  std::shared_ptr<crocoddyl::CostModelSum> costs;
  std::shared_ptr<crocoddyl::ConstraintModelManager> constraints;
};

template <class A, class B>
double max_abs(const A& a, const B& b) {
  if (a.rows() != b.rows() || a.cols() != b.cols()) return kInf;
  if (a.size() == 0) return 0.0;
  // inf - inf is nan: equal infinite bounds differ by 0.
  return (a.array() == b.array()).select(0.0, (a - b).array().abs()).maxCoeff();
}

double max_abs(const crocoddyl::ActionDataAbstract& a,
               const crocoddyl::ActionDataAbstract& b) {
  return std::max({std::abs(a.cost - b.cost), max_abs(a.xnext, b.xnext),
                   max_abs(a.r, b.r), max_abs(a.Fx, b.Fx), max_abs(a.Fu, b.Fu),
                   max_abs(a.Lx, b.Lx), max_abs(a.Lu, b.Lu),
                   max_abs(a.Lxx, b.Lxx), max_abs(a.Lxu, b.Lxu),
                   max_abs(a.Luu, b.Luu), max_abs(a.g, b.g),
                   max_abs(a.Gx, b.Gx), max_abs(a.Gu, b.Gu), max_abs(a.h, b.h),
                   max_abs(a.Hx, b.Hx), max_abs(a.Hu, b.Hu)});
}

/// The largest difference between the results of `a` and `b` (calc and
/// calcDiff, running and terminal) on random states and controls.
double difference(ActionModelAbstract& a, ActionModelAbstract& b) {
  if (a.get_nu() != b.get_nu() || a.get_nr() != b.get_nr() ||
      a.get_ng() != b.get_ng() || a.get_nh() != b.get_nh() ||
      a.get_ng_T() != b.get_ng_T() || a.get_nh_T() != b.get_nh_T()) {
    return kInf;
  }
  const auto& state = *a.get_state();
  auto da = a.createData();
  auto db = b.createData();
  double diff = 0.0;
  for (int trial = 0; trial < 5; ++trial) {
    Eigen::VectorXd x(state.get_nx());
    state.integrate(state.zero(), Eigen::VectorXd::Random(state.get_ndx()), x);
    const Eigen::VectorXd u = Eigen::VectorXd::Random(a.get_nu());
    a.calc(da, x, u);
    b.calc(db, x, u);
    a.calcDiff(da, x, u);
    b.calcDiff(db, x, u);
    diff = std::max(diff, max_abs(*da, *db));
    // crocoddyl's ConstraintModelManager sets the bounds in calc.
    diff = std::max({diff, max_abs(a.get_g_lb(), b.get_g_lb()),
                     max_abs(a.get_g_ub(), b.get_g_ub())});
    a.calc(da, x);
    b.calc(db, x);
    a.calcDiff(da, x);
    b.calcDiff(db, x);
    diff = std::max(diff, max_abs(*da, *db));
  }
  return diff;
}

void check_same(const std::string& what,
                const std::shared_ptr<ActionModelAbstract>& toml,
                const std::shared_ptr<ActionModelAbstract>& hand) {
  const double diff = difference(*toml, *hand);
  MESSAGE(what << ": max abs difference " << diff);
  CHECK(diff <= kTolerance);
}

Eigen::VectorXd values(std::initializer_list<double> list) {
  Eigen::VectorXd v(static_cast<Eigen::Index>(list.size()));
  Eigen::Index i = 0;
  for (double x : list) v[i++] = x;
  return v;
}

}  // namespace

TEST_CASE("the comparison sees a difference") {
  ByHand one(kPanda), two(kPanda);
  one.cost("x", std::make_shared<crocoddyl::ResidualModelState>(kPanda, 9));
  two.cost("x", std::make_shared<crocoddyl::ResidualModelState>(kPanda, 9),
           1.0 + 1e-6);
  CHECK(difference(*one.model(), *two.model()) > kTolerance);
}

TEST_CASE("dynamics free_fwd, integrator euler, actuation full") {
  const BuildContext context = context_of(kPanda);
  const std::string state_cost =
      "[models.m.costs.x]\nresidual = { type = \"state\" }\n";
  ByHand hand(kPanda);
  hand.cost("x", std::make_shared<crocoddyl::ResidualModelState>(kPanda, 9));
  check_same("free_fwd/euler/full", from_toml(state_cost, context),
             hand.model());
  check_same("euler with_cost_residual = false",
             from_toml(state_cost, context,
                       "{ type = \"euler\", with_cost_residual = false }"),
             hand.model(false));
  // The integrator's time step.
  CHECK(std::static_pointer_cast<crocoddyl::IntegratedActionModelEuler>(
            from_toml(state_cost, context))
            ->get_dt() == kDt);
}

TEST_CASE("actuation from the context") {
  BuildContext context = context_of(kPanda);
  context.actuation = std::make_shared<crocoddyl::ActuationModelFull>(kPanda);
  ByHand hand(kPanda, context.actuation);
  hand.cost("u", std::make_shared<crocoddyl::ResidualModelControl>(kPanda, 9));
  check_same(
      "actuation from BuildContext",
      from_toml("[models.m.costs.u]\nresidual = { type = \"control\" }\n",
                context, "{ type = \"euler\" }", ""),
      hand.model());
}

TEST_CASE("actuation floating_base") {
  const auto robot = test::panda(true);
  ByHand hand(robot, test::floating_base(robot));
  REQUIRE(hand.nu == 9);
  hand.cost("u", std::make_shared<crocoddyl::ResidualModelControl>(robot, 9));
  hand.cost("x", std::make_shared<crocoddyl::ResidualModelState>(robot, 9));
  check_same("actuation floating_base",
             from_toml("[models.m.costs.u]\nresidual = { type = \"control\" }\n"
                       "[models.m.costs.x]\nresidual = { type = \"state\" }\n",
                       context_of(robot), "{ type = \"euler\" }",
                       "actuation = { type = \"floating_base\" }\n"),
             hand.model());
}

TEST_CASE("residual state: xref") {
  const BuildContext context = context_of(kPanda);
  ByHand neutral(kPanda);
  neutral.cost("x", std::make_shared<crocoddyl::ResidualModelState>(kPanda, 9));
  check_same("residual state (default xref)",
             from_toml("[models.m.costs.x]\nresidual = { type = \"state\" }\n",
                       context),
             neutral.model());

  Eigen::VectorXd xref = Eigen::VectorXd::LinSpaced(18, -0.9, 0.8);
  std::string list;
  for (Eigen::Index i = 0; i < xref.size(); ++i) {
    list += (i ? ", " : "") + std::to_string(xref[i]);
    xref[i] = std::stod(std::to_string(xref[i]));  // as written
  }
  ByHand given(kPanda);
  given.cost("x",
             std::make_shared<crocoddyl::ResidualModelState>(kPanda, xref, 9));
  check_same("residual state (xref)",
             from_toml("[models.m.costs.x]\nresidual = { type = \"state\", "
                       "xref = [" +
                           list + "] }\n",
                       context),
             given.model());
}

TEST_CASE("residual control: uref") {
  const BuildContext context = context_of(kPanda);
  ByHand zero(kPanda);
  zero.cost("u", std::make_shared<crocoddyl::ResidualModelControl>(kPanda, 9));
  check_same(
      "residual control (default uref)",
      from_toml("[models.m.costs.u]\nresidual = { type = \"control\" }\n",
                context),
      zero.model());
  ByHand given(kPanda);
  given.cost("u", std::make_shared<crocoddyl::ResidualModelControl>(
                      kPanda, values({1, 2, 3, 4, 5, 6, 7, 8, 9})));
  check_same("residual control (uref)",
             from_toml("[models.m.costs.u]\nresidual = { type = \"control\", "
                       "uref = [1, 2, 3, 4, 5, 6, 7, 8, 9] }\n",
                       context),
             given.model());
}

TEST_CASE("residual control_grav") {
  ByHand hand(kPanda);
  hand.cost("g",
            std::make_shared<crocoddyl::ResidualModelControlGrav>(kPanda, 9));
  check_same("residual control_grav",
             from_toml("[models.m.costs.g]\n"
                       "residual = { type = \"control_grav\" }\n",
                       context_of(kPanda)),
             hand.model());
}

TEST_CASE("residual frame_placement: frame, pose") {
  const std::size_t hand_id = kPanda->get_pinocchio()->getFrameId("panda_hand");
  ByHand identity(kPanda);
  identity.cost("p", std::make_shared<crocoddyl::ResidualModelFramePlacement>(
                         kPanda, hand_id, pinocchio::SE3::Identity(), 9));
  check_same("residual frame_placement (identity)",
             from_toml("[models.m.costs.p]\nresidual = { type = "
                       "\"frame_placement\", frame = \"panda_hand\" }\n",
                       context_of(kPanda)),
             identity.model());

  // [x, y, z, w] = [0, 0, 1, 0]: half a turn about z.
  const pinocchio::SE3 pose(Eigen::Quaterniond(0, 0, 0, 1).toRotationMatrix(),
                            Eigen::Vector3d(0.4, -0.2, 0.6));
  ByHand given(kPanda);
  given.cost("p", std::make_shared<crocoddyl::ResidualModelFramePlacement>(
                      kPanda, hand_id, pose, 9));
  check_same("residual frame_placement (pose)",
             from_toml("[models.m.costs.p.residual]\n"
                       "type = \"frame_placement\"\nframe = \"panda_hand\"\n"
                       "pose = { translation = [0.4, -0.2, 0.6], "
                       "quaternion = [0, 0, 1, 0] }\n",
                       context_of(kPanda)),
             given.model());
}

TEST_CASE("residual frame_translation: frame, translation") {
  const std::size_t id = kPanda->get_pinocchio()->getFrameId("panda_link4");
  ByHand hand(kPanda);
  hand.cost("t", std::make_shared<crocoddyl::ResidualModelFrameTranslation>(
                     kPanda, id, Eigen::Vector3d(0.1, 0.2, 0.3), 9));
  check_same("residual frame_translation",
             from_toml("[models.m.costs.t]\nresidual = { type = "
                       "\"frame_translation\", frame = \"panda_link4\", "
                       "translation = [0.1, 0.2, 0.3] }\n",
                       context_of(kPanda)),
             hand.model());
}

TEST_CASE("residual frame_rotation: frame, quaternion") {
  const std::size_t id = kPanda->get_pinocchio()->getFrameId("panda_hand");
  // [x, y, z, w]: w last; Eigen's constructor takes it first.
  const Eigen::Quaterniond q = Eigen::Quaterniond(0.5, 0.5, -0.5, 0.5);
  ByHand hand(kPanda);
  hand.cost("r", std::make_shared<crocoddyl::ResidualModelFrameRotation>(
                     kPanda, id, q.toRotationMatrix(), 9));
  check_same("residual frame_rotation",
             from_toml("[models.m.costs.r]\nresidual = { type = "
                       "\"frame_rotation\", frame = \"panda_hand\", "
                       "quaternion = [0.5, -0.5, 0.5, 0.5] }\n",
                       context_of(kPanda)),
             hand.model());
}

TEST_CASE("residual frame_velocity: frame, twist, reference_frame") {
  const std::size_t id = kPanda->get_pinocchio()->getFrameId("panda_hand");
  const pinocchio::Motion twist(Eigen::Vector3d(1, 2, 3),
                                Eigen::Vector3d(4, 5, 6));
  const std::pair<std::string, pinocchio::ReferenceFrame> frames[] = {
      {"world", pinocchio::WORLD},
      {"local", pinocchio::LOCAL},
      {"local_world_aligned", pinocchio::LOCAL_WORLD_ALIGNED}};
  for (const auto& [name, frame] : frames) {
    ByHand hand(kPanda);
    hand.cost("v", std::make_shared<crocoddyl::ResidualModelFrameVelocity>(
                       kPanda, id, twist, frame, 9));
    check_same("residual frame_velocity (" + name + ")",
               from_toml("[models.m.costs.v.residual]\n"
                         "type = \"frame_velocity\"\nframe = \"panda_hand\"\n"
                         "twist = [1, 2, 3, 4, 5, 6]\nreference_frame = \"" +
                             name + "\"\n",
                         context_of(kPanda)),
               hand.model());
  }
  // The default is world.
  ByHand world(kPanda);
  world.cost("v",
             std::make_shared<crocoddyl::ResidualModelFrameVelocity>(
                 kPanda, id, pinocchio::Motion::Zero(), pinocchio::WORLD, 9));
  check_same("residual frame_velocity (defaults)",
             from_toml("[models.m.costs.v]\nresidual = { type = "
                       "\"frame_velocity\", frame = \"panda_hand\" }\n",
                       context_of(kPanda)),
             world.model());
}

TEST_CASE("cost item: weight, active; activation quad, weighted_quad") {
  const std::size_t id = kPanda->get_pinocchio()->getFrameId("panda_hand");
  auto placement = [&] {
    return std::make_shared<crocoddyl::ResidualModelFramePlacement>(
        kPanda, id, pinocchio::SE3::Identity(), 9);
  };
  const std::string residual =
      "residual = { type = \"frame_placement\", frame = \"panda_hand\" }\n";

  ByHand quad(kPanda);
  quad.cost("p", placement(), 2.5);
  check_same("activation quad",
             from_toml("[models.m.costs.p]\n" + residual +
                           "weight = 2.5\nactivation = { type = \"quad\" }\n",
                       context_of(kPanda)),
             quad.model());

  ByHand scalar(kPanda);
  scalar.cost("p", placement(), 1.0,
              std::make_shared<crocoddyl::ActivationModelWeightedQuad>(
                  Eigen::VectorXd::Constant(6, 3.0)));
  check_same("activation weighted_quad (scalar)",
             from_toml("[models.m.costs.p]\n" + residual +
                           "activation = { type = \"weighted_quad\", "
                           "weights = 3 }\n",
                       context_of(kPanda)),
             scalar.model());

  ByHand vector(kPanda);
  vector.cost("p", placement(), 1.0,
              std::make_shared<crocoddyl::ActivationModelWeightedQuad>(
                  values({1, 2, 3, 4, 5, 0})));
  check_same("activation weighted_quad (vector)",
             from_toml("[models.m.costs.p]\n" + residual +
                           "activation = { type = \"weighted_quad\", "
                           "weights = [1, 2, 3, 4, 5, 0] }\n",
                       context_of(kPanda)),
             vector.model());

  // An inactive cost is kept, and computes nothing.
  ByHand inactive(kPanda);
  inactive.costs->addCost(
      "p", std::make_shared<crocoddyl::CostModelResidual>(kPanda, placement()),
      1.0, false);
  check_same("cost item active = false",
             from_toml("[models.m.costs.p]\n" + residual + "active = false\n",
                       context_of(kPanda)),
             inactive.model());
}

TEST_CASE("constraint residual: residual, lower, upper, terminal") {
  const std::size_t id = kPanda->get_pinocchio()->getFrameId("panda_hand");
  auto translation = [&] {
    return std::make_shared<crocoddyl::ResidualModelFrameTranslation>(
        kPanda, id, Eigen::Vector3d::Zero(), 9);
  };
  const std::string residual =
      "residual = { type = \"frame_translation\", frame = \"panda_hand\" }\n";

  ByHand bounds(kPanda);
  bounds.constraint("k", std::make_shared<crocoddyl::ConstraintModelResidual>(
                             kPanda, translation(), values({-1, -2, -kInf}),
                             values({0.5, 0.5, 0.5})));
  check_same("constraint residual (bounds)",
             from_toml("[models.m.constraints.k]\n" + residual +
                           "lower = [-1, -2, -inf]\nupper = 0.5\n",
                       context_of(kPanda)),
             bounds.model());

  ByHand defaults(kPanda);
  defaults.constraint(
      "k", std::make_shared<crocoddyl::ConstraintModelResidual>(
               kPanda, translation(), Eigen::VectorXd::Constant(3, -kInf),
               Eigen::VectorXd::Constant(3, kInf)));
  check_same(
      "constraint residual (defaults)",
      from_toml("[models.m.constraints.k]\n" + residual, context_of(kPanda)),
      defaults.model());

  ByHand running(kPanda);
  running.constraint("k", std::make_shared<crocoddyl::ConstraintModelResidual>(
                              kPanda, translation(), Eigen::VectorXd::Zero(3),
                              Eigen::VectorXd::Constant(3, kInf), false));
  const auto toml = from_toml(
      "[models.m.constraints.k]\n" + residual + "lower = 0\nterminal = false\n",
      context_of(kPanda));
  check_same("constraint residual (terminal = false)", toml, running.model());
  CHECK(toml->get_ng_T() == 0);

  // An inactive constraint is kept, and computes nothing.
  ByHand inactive(kPanda);
  inactive.constraints =
      std::make_shared<crocoddyl::ConstraintModelManager>(kPanda, 9);
  inactive.constraints->addConstraint(
      "k",
      std::make_shared<crocoddyl::ConstraintModelResidual>(
          kPanda, translation(), Eigen::VectorXd::Constant(3, -kInf),
          Eigen::VectorXd::Constant(3, kInf)),
      false);
  check_same(
      "constraint item active = false",
      from_toml("[models.m.constraints.k]\n" + residual + "active = false\n",
                context_of(kPanda)),
      inactive.model());
}

TEST_CASE("constraint control_limit: bounds from effortLimit") {
  const Eigen::VectorXd effort = kPanda->get_pinocchio()->effortLimit;
  REQUIRE(effort.size() == 9);
  CHECK(effort[0] == 87.0);
  ByHand hand(kPanda);
  hand.constraint(
      "u",
      std::make_shared<crocoddyl::ConstraintModelResidual>(
          kPanda, std::make_shared<crocoddyl::ResidualModelControl>(kPanda, 9),
          -effort, effort, false));
  const auto built =
      from_toml("[models.m.constraints.u]\ntype = \"control_limit\"\n",
                context_of(kPanda));
  check_same("constraint control_limit", built, hand.model());
  CHECK(built->get_ng() == 9);
  CHECK(built->get_ng_T() == 0);  // No control on the terminal node.

  // With a floating base, the actuated joints are the last nu.
  const auto robot = test::panda(true);
  ByHand floating(robot, test::floating_base(robot));
  const Eigen::VectorXd tail = robot->get_pinocchio()->effortLimit.tail(9);
  CHECK(tail == effort);
  floating.constraint(
      "u",
      std::make_shared<crocoddyl::ConstraintModelResidual>(
          robot, std::make_shared<crocoddyl::ResidualModelControl>(robot, 9),
          -tail, tail, false));
  check_same("constraint control_limit (floating base)",
             from_toml("[models.m.constraints.u]\ntype = \"control_limit\"\n",
                       context_of(robot), "{ type = \"euler\" }",
                       "actuation = { type = \"floating_base\" }\n"),
             floating.model());
}
