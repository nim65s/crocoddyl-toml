#include "robot.hpp"

#include <crocoddyl/multibody/actuations/floating-base.hpp>
#include <pinocchio/multibody/joint/joint-free-flyer.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace test {

std::shared_ptr<crocoddyl::StateMultibody> panda(bool free_flyer) {
  const std::string urdf =
      EXAMPLE_ROBOT_DATA_MODEL_DIR "/panda_description/urdf/panda.urdf";
  auto model = std::make_shared<pinocchio::Model>();
  if (free_flyer) {
    pinocchio::urdf::buildModel(urdf, pinocchio::JointModelFreeFlyer(), *model);
  } else {
    pinocchio::urdf::buildModel(urdf, *model);
  }
  return std::make_shared<crocoddyl::StateMultibody>(model);
}

std::shared_ptr<crocoddyl::ActuationModelAbstract> floating_base(
    const std::shared_ptr<crocoddyl::StateMultibody>& state) {
  return std::make_shared<crocoddyl::ActuationModelFloatingBase>(state);
}

}  // namespace test
