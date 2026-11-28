// The registry under the generated registration functions.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include "crocoddyl-toml/detail/parse.hpp"
#include "crocoddyl-toml/document.hpp"
#include "crocoddyl-toml/types.hpp"

using namespace crocoddyl_toml;

namespace {

/// The state residual's build function, as the registry keeps it.
const std::any kBuild =
    detail::erase_build<StateResidualSpec, crocoddyl::ResidualModelAbstract,
                        ResidualArgs>(&build);

}  // namespace

TEST_CASE("registering the built-in types is idempotent") {
  CHECK_NOTHROW(register_crocoddyl_toml_types());
  CHECK_NOTHROW(register_crocoddyl_toml_types());
}

TEST_CASE("a name registered twice throws") {
  register_crocoddyl_toml_types();
  CHECK_THROWS_WITH_AS(
      detail::register_type("residual", "state",
                            &detail::parse_as<StateResidualSpec>, kBuild),
      "crocoddyl-toml: the residual type \"state\" is registered twice",
      std::logic_error);
}

TEST_CASE("each registered type has its build function") {
  register_crocoddyl_toml_types();
  using Build =
      detail::BuildFunction<crocoddyl::ResidualModelAbstract, ResidualArgs>;
  CHECK(std::any_cast<Build>(&detail::find_build("residual", "state")) !=
        nullptr);
  CHECK_THROWS_WITH_AS(
      detail::find_build("residual", "stat"),
      "crocoddyl-toml: the residual type \"stat\" is not registered",
      std::logic_error);
}

TEST_CASE("the families are fixed") {
  CHECK_THROWS_WITH_AS(
      detail::register_type("friction", "cone",
                            &detail::parse_as<StateResidualSpec>, kBuild),
      "crocoddyl-toml: unknown family \"friction\" (families: dynamics, "
      "integrator, actuation, residual, activation, constraint)",
      std::logic_error);
}

TEST_CASE("files read the types registered so far") {
  const std::string text =
      "format = 1\n"
      "[models.m]\n"
      "dynamics = { type = \"free_fwd\" }\n"
      "integrator = { type = \"euler\" }\n"
      "costs.c.residual = { type = \"state_copy\", xref = [1] }\n";
  CHECK_THROWS_AS(load_string(text, "test.toml"), ParseError);
  detail::register_type("residual", "state_copy",
                        &detail::parse_as<StateResidualSpec>, kBuild);
  const Document doc = load_string(text, "test.toml");
  const TypedSpec& residual = doc.models.at("m").costs.at("c").residual;
  CHECK(residual.type == "state_copy");
  CHECK(residual.as<StateResidualSpec>().xref->size() == 1);
}
