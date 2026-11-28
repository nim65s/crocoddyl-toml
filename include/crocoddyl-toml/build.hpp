#pragma once

// Building crocoddyl models from a Document, and what a type's build function
// receives. Only forward declarations of crocoddyl and pinocchio here: every
// generated type header includes this file.

#include <crocoddyl/core/fwd.hpp>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <pinocchio/geometry/fwd.hpp>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>

#include "crocoddyl-toml/spec.hpp"

namespace crocoddyl {
// From crocoddyl/multibody/fwd.hpp, which pulls in most of pinocchio.
template <typename Scalar>
class StateMultibodyTpl;
typedef StateMultibodyTpl<double> StateMultibody;
}  // namespace crocoddyl

namespace crocoddyl_toml {

struct Document;

/// An error found when building: an unknown frame, a size that does not match
/// the robot, ... The message starts with file:line:col and the key path,
/// as ParseError's: "goal.toml:14:1: models.running.costs.goal.activation.
/// weights: expected 6 values (nr of frame_placement), got 3".
class BuildError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/// What the application gives to build models.
struct BuildContext {
  std::shared_ptr<crocoddyl::StateMultibody> state;
  /// nullptr: each model builds its own from its `actuation` key. If both are
  /// given, build_model throws BuildError.
  std::shared_ptr<crocoddyl::ActuationModelAbstract> actuation;
  /// nullptr if no type uses it.
  std::shared_ptr<pinocchio::GeometryModel> geometry;
};

/// Builds model `model` of `document` with time step `dt` (seconds, >= 0):
/// new objects on every call, so that no two nodes share any, except the
/// state, actuation and geometry of `context`. Setup only. Throws BuildError
/// with the key path on an unknown model or frame, or a size that does not
/// match the robot.
std::shared_ptr<crocoddyl::ActionModelAbstract> build_model(
    const Document& document, std::string_view model,
    const BuildContext& context, double dt);

/// Builds the problem of `document`'s [problem] table: for each item of
/// `nodes`, `count` running models with its `dt`, then the terminal model
/// with dt = 0. Throws BuildError if there is no [problem] table, if `x0` is
/// not of size nx, and as build_model.
std::shared_ptr<crocoddyl::ShootingProblem> build_problem(
    const Document& document, const BuildContext& context,
    const Eigen::VectorXd& x0);

/// Where a typed table was read, for the errors of its build function.
class Where {
 public:
  /// `position.line == 0`: the position is unknown.
  Where(std::filesystem::path source, KeyPath path,
        toml::source_position position);
  /// The table `spec` was read from, in file `source`.
  Where(std::filesystem::path source, const TypedSpec& spec);

  const std::filesystem::path& source() const { return source_; }
  const KeyPath& path() const { return path_; }

  /// Throws BuildError "file:line:col: path: message".
  [[noreturn]] void fail(std::string_view message) const;
  /// Throws BuildError at key `key` of this table.
  [[noreturn]] void fail(std::string_view key, std::string_view message) const;

  /// `value` with `size` items, a scalar being broadcast. Throws BuildError
  /// at `key` otherwise; `size_name` says where the size comes from:
  /// "nr of frame_placement".
  Eigen::VectorXd sized(std::string_view key,
                        const std::variant<double, Eigen::VectorXd>& value,
                        std::size_t size, std::string_view size_name) const;
  Eigen::VectorXd sized(std::string_view key, const Eigen::VectorXd& value,
                        std::size_t size, std::string_view size_name) const;

 private:
  std::filesystem::path source_;
  KeyPath path_;
  toml::source_position position_;
};

/// The index of frame `name` of the robot model. Throws BuildError at `key`
/// of `where` if there is none.
std::size_t frame_id(const crocoddyl::StateMultibody& state,
                     const std::string& name, const Where& where,
                     std::string_view key = "frame");

// What the build function of each family receives, besides its struct and
// its Where. The signature of a type's build function is
//   std::shared_ptr<Model> build(const <Type><Family>Spec& spec,
//                                const <Family>Args& args, const Where& where);
// with Model the crocoddyl base class of the family.

/// dynamics: Model = crocoddyl::DifferentialActionModelAbstract.
struct DynamicsArgs {
  const BuildContext& context;
  std::shared_ptr<crocoddyl::ActuationModelAbstract> actuation;
  std::shared_ptr<crocoddyl::CostModelSum> costs;
  /// nullptr if the model has no constraints.
  std::shared_ptr<crocoddyl::ConstraintModelManager> constraints;
};

/// integrator: Model = crocoddyl::ActionModelAbstract.
struct IntegratorArgs {
  std::shared_ptr<crocoddyl::DifferentialActionModelAbstract> dynamics;
  double dt;  ///< seconds
};

/// actuation: Model = crocoddyl::ActuationModelAbstract.
struct ActuationArgs {
  const BuildContext& context;
};

/// residual: Model = crocoddyl::ResidualModelAbstract.
struct ResidualArgs {
  const BuildContext& context;
  std::size_t nu;  ///< of the actuation
};

/// activation: Model = crocoddyl::ActivationModelAbstract.
struct ActivationArgs {
  std::size_t nr;             ///< of the residual
  std::string_view residual;  ///< type of the residual, for messages
};

/// constraint: Model = crocoddyl::ConstraintModelAbstract.
struct ConstraintArgs {
  const BuildContext& context;
  std::size_t nu;  ///< of the actuation
};

/// Builds a residual table with its type's build function, for types that
/// hold one (a constraint). `source` is Document::source.
std::shared_ptr<crocoddyl::ResidualModelAbstract> build_residual(
    const TypedSpec& residual, const ResidualArgs& args,
    const std::filesystem::path& source);

}  // namespace crocoddyl_toml
