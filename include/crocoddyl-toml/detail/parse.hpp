#pragma once

// Reading functions and the type registry, for the generated code only.

#include <any>
#include <array>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "crocoddyl-toml/build.hpp"
#include "crocoddyl-toml/errors.hpp"
#include "crocoddyl-toml/spec.hpp"

namespace crocoddyl_toml::detail {

inline constexpr std::size_t kUnbounded =
    std::numeric_limits<std::size_t>::max();

/// A lower bound (schema `minimum` or `exclusiveMinimum`). The default lets
/// every number through.
struct Minimum {
  double value = -std::numeric_limits<double>::infinity();
  bool exclusive = false;
};

/// Throws ParseError "file:line:col: path: message", at `source`.
[[noreturn]] void fail(const toml::source_region& source, const KeyPath& path,
                       std::string_view message);

/// Throws on a key of `table` that is neither in `keys` nor in `parent_keys`.
void check_keys(const toml::table& table, const KeyPath& path,
                std::initializer_list<std::string_view> keys,
                const std::vector<std::string_view>& parent_keys);
/// The value of `key`; throws if it is missing.
const toml::node& require(const toml::table& table, std::string_view key,
                          const KeyPath& path);

const toml::table& read_table(const toml::node& node, const KeyPath& path);
const toml::array& read_array(const toml::node& node, const KeyPath& path,
                              std::size_t min_items, std::size_t max_items);
/// A float or an integer, at or above `minimum`; inf and -inf, not nan.
double read_number(const toml::node& node, const KeyPath& path,
                   const Minimum& minimum = {});
int read_integer(const toml::node& node, const KeyPath& path,
                 const Minimum& minimum = {});
bool read_boolean(const toml::node& node, const KeyPath& path);
std::string read_string(const toml::node& node, const KeyPath& path);
std::string read_enum(const toml::node& node, const KeyPath& path,
                      std::initializer_list<std::string_view> values);
/// `minimum` applies to each item.
Eigen::VectorXd read_vector(const toml::node& node, const KeyPath& path,
                            std::size_t min_items = 0,
                            std::size_t max_items = kUnbounded,
                            const Minimum& minimum = {});
/// A number (to broadcast once the size is known) or an array of numbers.
std::variant<double, Eigen::VectorXd> read_scalar_or_vector(
    const toml::node& node, const KeyPath& path, const Minimum& minimum = {});
/// [x, y, z, w], a unit quaternion.
Eigen::Quaterniond read_quaternion(const toml::node& node, const KeyPath& path);
/// [vx, vy, vz, wx, wy, wz].
pinocchio::Motion read_motion(const toml::node& node, const KeyPath& path);
/// { translation = [x, y, z], quaternion = [x, y, z, w] }, each part
/// defaulting to the identity.
pinocchio::SE3 read_pose(const toml::node& node, const KeyPath& path);

/// Reads a table holding one type of `family`, chosen by its `type` key
/// (`default_type` if absent and not empty), with the registered parser.
TypedSpec read_typed(const toml::table& table, std::string_view family,
                     const KeyPath& path,
                     const std::vector<std::string_view>& parent_keys = {},
                     std::string_view default_type = {});
/// The type `type` of `family` with all its defaults, for an absent key of
/// `parent`.
TypedSpec default_typed(const toml::table& parent, std::string_view family,
                        std::string_view type, const KeyPath& path);

/// A table of named items (models, costs, ...).
template <class T>
std::map<std::string, T, std::less<>> read_map(const toml::node& node,
                                               const KeyPath& path) {
  std::map<std::string, T, std::less<>> items;
  for (auto&& [key, value] : read_table(node, path)) {
    const KeyPath item = path / key.str();
    items.emplace(key.str(), T::parse(read_table(value, item), item));
  }
  return items;
}

/// An array of tables.
template <class T>
std::vector<T> read_list(const toml::node& node, const KeyPath& path,
                         std::size_t min_items = 0,
                         std::size_t max_items = kUnbounded) {
  const toml::array& array = read_array(node, path, min_items, max_items);
  std::vector<T> items;
  items.reserve(array.size());
  for (std::size_t i = 0; i < array.size(); ++i) {
    items.push_back(T::parse(read_table(array[i], path[i]), path[i]));
  }
  return items;
}

using ParseFunction = std::any (*)(const toml::table&, const KeyPath&,
                                   const std::vector<std::string_view>&);

template <class T>
std::any parse_as(const toml::table& table, const KeyPath& path,
                  const std::vector<std::string_view>& parent_keys) {
  return T::parse(table, path, parent_keys);
}

/// A build function with its struct in an std::any, as the registry keeps
/// it.
template <class Model, class Args>
using BuildFunction = std::function<std::shared_ptr<Model>(
    const std::any&, const Args&, const Where&)>;

/// `build`, a type's build function, as the registry keeps it.
template <class Spec, class Model, class Args>
std::any erase_build(std::shared_ptr<Model> (*build)(const Spec&, const Args&,
                                                     const Where&)) {
  return BuildFunction<Model, Args>(
      [build](const std::any& spec, const Args& args, const Where& where) {
        return build(std::any_cast<const Spec&>(spec), args, where);
      });
}

/// The families, fixed: libraries add types, never families.
inline constexpr std::array<std::string_view, 6> kFamilies = {
    "dynamics", "integrator", "actuation",
    "residual", "activation", "constraint"};

/// Adds a type to the registry. Throws std::logic_error if `family` is not
/// one of kFamilies or already has a type of that name.
void register_type(std::string_view family, std::string_view type,
                   ParseFunction parse, std::any build);

/// The build function of a registered type, as erase_build made it. Throws
/// std::logic_error if the type is not registered.
const std::any& find_build(std::string_view family, std::string_view type);

}  // namespace crocoddyl_toml::detail
