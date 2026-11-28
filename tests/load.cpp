// Loading a whole file: format, structure, application tables and errors.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include <string>

#include "crocoddyl-toml/document.hpp"
#include "crocoddyl-toml/residual/frame_placement.hpp"

using namespace crocoddyl_toml;

namespace {

const std::string kFiles = TEST_FILES_DIR;

/// The ParseError message of loading `text`, or "" if it loads.
std::string error_of(const std::string& text) {
  try {
    load_string(text, "test.toml");
  } catch (const ParseError& error) {
    return error.what();
  }
  return "";
}

const std::string kModel =
    "format = 1\n"
    "[models.m]\n"
    "dynamics = { type = \"free_fwd\" }\n"
    "integrator = { type = \"euler\" }\n";

}  // namespace

TEST_CASE("the documentation's example loads") {
  const Document doc = load_file(kFiles + "/goal.toml");
  CHECK(doc.source == kFiles + "/goal.toml");
  REQUIRE(doc.models.size() == 2);
  const ModelSpec& running = doc.models.at("running");
  CHECK(running.dynamics.type == "free_fwd");
  CHECK(running.integrator.type == "euler");
  REQUIRE(running.actuation);
  CHECK(running.actuation->type == "full");
  CHECK(running.costs.size() == 3);
  CHECK(running.constraints.empty());
  const CostSpec& goal = running.costs.at("goal_tracking");
  CHECK(goal.residual.type == "frame_placement");
  CHECK(goal.residual.as<FramePlacementResidualSpec>().frame == "panda_hand");
  CHECK(goal.activation.type == "weighted_quad");
  CHECK(doc.models.at("terminal").costs.size() == 2);
  REQUIRE(doc.problem);
  REQUIRE(doc.problem->nodes.size() == 2);
  CHECK(doc.problem->nodes[1].model == "running");
  CHECK(doc.problem->nodes[1].count == 10);
  CHECK(doc.problem->nodes[1].dt == 0.02);
  CHECK(doc.problem->terminal == "terminal");
}

TEST_CASE("a typed table remembers where it was read") {
  const Document doc = load_file(kFiles + "/goal.toml");
  const TypedSpec& residual =
      doc.models.at("running").costs.at("goal_tracking").residual;
  CHECK(residual.path.str() == "models.running.costs.goal_tracking.residual");
  CHECK(residual.position.line == 17);
  CHECK(residual.position.column == 12);
  // An absent activation is the default quad, placed at its parent.
  const Document quad = load_string(kModel +
                                        "[models.m.costs.c]\n"
                                        "residual = { type = \"state\" }\n",
                                    "test.toml");
  const TypedSpec& activation = quad.models.at("m").costs.at("c").activation;
  CHECK(activation.type == "quad");
  CHECK(activation.path.str() == "models.m.costs.c.activation");
  CHECK(activation.position.line == 5);
}

TEST_CASE("application tables are kept untouched, with their positions") {
  const Document doc = load_file(kFiles + "/goal.toml");
  REQUIRE(doc.extra.size() == 1);
  const toml::array* update = doc.extra["my_controller"]["update"].as_array();
  REQUIRE(update != nullptr);
  CHECK((*update)[0].value<std::string>() == "state_reg");
  CHECK(update->source().begin.line == 41);
  CHECK(*update->source().path == kFiles + "/goal.toml");
}

TEST_CASE("a file without models or problem is valid") {
  const Document doc = load_string("format = 1\n[app]\nx = 1\n", "test.toml");
  CHECK(doc.models.empty());
  CHECK_FALSE(doc.problem);
  CHECK(doc.extra.contains("app"));
}

TEST_CASE("format") {
  CHECK(error_of("[models]\n") ==
        "test.toml:1:1: format: missing mandatory key");
  CHECK(error_of("format = 2\n") ==
        "test.toml:1:10: format: unsupported format 2, this version of "
        "crocoddyl-toml reads format = 1");
  CHECK(error_of("format = \"1\"\n") ==
        "test.toml:1:10: format: expected an integer, got a string");
  CHECK(error_of("format = 1.0\n") ==
        "test.toml:1:10: format: expected an integer, got a float");
}

TEST_CASE("a top-level key that is not a table is unknown") {
  CHECK(error_of("format = 1\nformt = 1\n") ==
        "test.toml:2:1: formt: unknown key (top-level keys other than "
        "format, models and problem are application tables)");
}

TEST_CASE("a TOML syntax error has file:line:col") {
  CHECK(error_of("format = 1\nx = [1,\n") ==
        "test.toml:2:9: Error while parsing array: encountered end-of-file");
}

TEST_CASE("load_file names the file") {
  CHECK_THROWS_WITH_AS(load_file("/nonexistent/ocp.toml"),
                       "/nonexistent/ocp.toml: cannot open the file",
                       ParseError);
  try {
    load_file(kFiles + "/unknown_key.toml");
    FAIL("unknown_key.toml loaded");
  } catch (const ParseError& error) {
    CHECK(std::string(error.what()) ==
          kFiles +
              "/unknown_key.toml:10:39: "
              "models.m.costs.goal_tracking.residual.frmae: unknown key "
              "(known keys: frame, pose, type)");
  }
}

TEST_CASE("unknown key") {
  CHECK(error_of(kModel + "dynamic = { type = \"free_fwd\" }\n") ==
        "test.toml:5:1: models.m.dynamic: unknown key (known keys: "
        "actuation, constraints, costs, dynamics, integrator)");
  CHECK(error_of(kModel + "[models.m.costs.c]\n"
                          "residual = { type = \"state\", x = 1 }\n") ==
        "test.toml:6:30: models.m.costs.c.residual.x: unknown key (known "
        "keys: type, xref)");
  CHECK(error_of(kModel + "[models.m.costs.c]\n"
                          "residual = { type = \"control_grav\", x = 1 }\n") ==
        "test.toml:6:37: models.m.costs.c.residual.x: unknown key (known "
        "keys: type)");
}

TEST_CASE("wrong type") {
  CHECK(error_of(kModel + "[models.m.costs.c]\n"
                          "weight = \"heavy\"\n"
                          "residual = { type = \"state\" }\n") ==
        "test.toml:6:10: models.m.costs.c.weight: expected a number, got a "
        "string");
  CHECK(error_of(kModel + "[models.m.costs.c]\nresidual = \"state\"\n") ==
        "test.toml:6:12: models.m.costs.c.residual: expected a table, got a "
        "string");
  CHECK(error_of("format = 1\nmodels = 3\n") ==
        "test.toml:2:10: models: expected a table, got an integer");
}

TEST_CASE("missing mandatory key") {
  CHECK(error_of("format = 1\n[models.m]\n"
                 "dynamics = { type = \"free_fwd\" }\n") ==
        "test.toml:2:1: models.m.integrator: missing mandatory key");
  CHECK(error_of(kModel + "[models.m.costs.c]\nweight = 1.0\n") ==
        "test.toml:5:1: models.m.costs.c.residual: missing mandatory key");
}

TEST_CASE("unknown type lists the known ones") {
  CHECK(error_of(kModel + "[models.m.costs.c]\n"
                          "residual = { type = \"stat\" }\n") ==
        "test.toml:6:21: models.m.costs.c.residual.type: unknown residual "
        "type \"stat\" (known: control, control_grav, frame_placement, "
        "frame_rotation, frame_translation, frame_velocity, state)");
  CHECK(error_of(kModel + "[models.m.costs.c]\nresidual = {}\n") ==
        "test.toml:6:12: models.m.costs.c.residual.type: missing mandatory "
        "key (residual types: control, control_grav, frame_placement, "
        "frame_rotation, frame_translation, frame_velocity, state)");
  CHECK(error_of("format = 1\n[models.m]\n"
                 "dynamics = { type = \"rk4\" }\n") ==
        "test.toml:3:21: models.m.dynamics.type: unknown dynamics type "
        "\"rk4\" (known: free_fwd)");
}

TEST_CASE("problem") {
  const std::string problem = kModel + "[problem]\n";
  CHECK(error_of(problem + "nodes = []\nterminal = \"m\"\n") ==
        "test.toml:6:9: problem.nodes: expected at least 1 value, got 0");
  CHECK(error_of(problem +
                 "nodes = [{ model = \"m\", count = 2.0, dt = 0.1 }]\n"
                 "terminal = \"m\"\n") ==
        "test.toml:6:33: problem.nodes[0].count: expected an integer, got a "
        "float");
  CHECK(error_of(problem +
                 "nodes = [{ model = \"m\", count = 2, dt = 0.1, x = 0 }]\n"
                 "terminal = \"m\"\n") ==
        "test.toml:6:46: problem.nodes[0].x: unknown key (known keys: count, "
        "dt, model)");
  CHECK(error_of(problem +
                 "nodes = [{ model = \"m\", count = 2, dt = 0.1 }]\n") ==
        "test.toml:5:1: problem.terminal: missing mandatory key");
  CHECK(error_of(problem + "nodes = [{ model = \"m\", dt = 0.1 }]\n") ==
        "test.toml:6:10: problem.nodes[0].count: missing mandatory key");
  CHECK(error_of(problem + "nodes = [{ model = \"m\", count = 0, dt = 0.1 }]\n"
                           "terminal = \"m\"\n") ==
        "test.toml:6:33: problem.nodes[0].count: expected an integer >= 1, "
        "got 0");
  CHECK(error_of(problem + "nodes = [{ model = \"m\", count = 1, dt = 0 }]\n"
                           "terminal = \"m\"\n") ==
        "test.toml:6:41: problem.nodes[0].dt: expected a number > 0, got 0");
  CHECK(error_of(problem +
                 "nodes = [{ model = \"m\", count = 1, dt = -0.01 }]\n"
                 "terminal = \"m\"\n") ==
        "test.toml:6:41: problem.nodes[0].dt: expected a number > 0, got "
        "-0.01");
  // Integers are numbers: dt = 1 is one second.
  const Document doc = load_string(
      problem +
          "nodes = [{ model = \"m\", count = 2, dt = 1 }]\nterminal = \"m\"\n",
      "test.toml");
  CHECK(doc.problem->nodes[0].dt == 1.0);
}

TEST_CASE("the problem names models of the file") {
  const std::string problem = kModel + "[problem]\n";
  CHECK(error_of(problem + "nodes = [{ model = \"m\", count = 1, dt = 0.1 },\n"
                           "         { model = \"x\", count = 1, dt = 0.1 }]\n"
                           "terminal = \"m\"\n") ==
        "test.toml:7:20: problem.nodes[1].model: unknown model \"x\" "
        "(models: m)");
  CHECK(error_of(problem + "nodes = [{ model = \"m\", count = 1, dt = 0.1 }]\n"
                           "terminal = \"t\"\n") ==
        "test.toml:7:12: problem.terminal: unknown model \"t\" (models: m)");
}

TEST_CASE("key paths quote keys that are not bare") {
  CHECK(error_of(kModel + "[models.m.costs.\"my cost\"]\nweight = 1.0\n") ==
        "test.toml:5:1: models.m.costs.'my cost'.residual: missing "
        "mandatory key");
}
