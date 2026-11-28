#pragma once

// example-robot-data's panda, for the build tests.

#include <crocoddyl/core/actuation-base.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
#include <memory>

namespace test {

/// The panda arm (nq = nv = 9: seven joints and two fingers), with a free
/// flyer at its root if `free_flyer`.
std::shared_ptr<crocoddyl::StateMultibody> panda(bool free_flyer = false);

/// crocoddyl::ActuationModelFloatingBase, created where NDEBUG is defined
/// (see CMakeLists.txt, src/build/actuation.cpp).
std::shared_ptr<crocoddyl::ActuationModelAbstract> floating_base(
    const std::shared_ptr<crocoddyl::StateMultibody>& state);

}  // namespace test
