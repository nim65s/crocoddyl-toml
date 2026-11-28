#include "crocoddyl-toml/detail/parse.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <sstream>

namespace crocoddyl_toml {

namespace {

bool is_bare_key(std::string_view key) {
  return !key.empty() && std::all_of(key.begin(), key.end(), [](char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
           (c >= '0' && c <= '9') || c == '_' || c == '-';
  });
}

}  // namespace

KeyPath KeyPath::operator/(std::string_view key) const {
  std::string path = path_.empty() ? "" : path_ + ".";
  if (is_bare_key(key)) {
    path += key;
  } else {
    std::ostringstream quoted;
    quoted << toml::value<std::string>(std::string(key));
    path += quoted.str();
  }
  return KeyPath(std::move(path));
}

KeyPath KeyPath::operator[](std::size_t index) const {
  return KeyPath(path_ + "[" + std::to_string(index) + "]");
}

namespace detail {

namespace {

std::string_view type_name(const toml::node& node) {
  switch (node.type()) {
    case toml::node_type::table:
      return "a table";
    case toml::node_type::array:
      return "an array";
    case toml::node_type::string:
      return "a string";
    case toml::node_type::integer:
      return "an integer";
    case toml::node_type::floating_point:
      return "a float";
    case toml::node_type::boolean:
      return "a boolean";
    case toml::node_type::date:
      return "a date";
    case toml::node_type::time:
      return "a time";
    case toml::node_type::date_time:
      return "a date-time";
    case toml::node_type::none:
      break;
  }
  return "nothing";
}

[[noreturn]] void expected(const toml::node& node, const KeyPath& path,
                           std::string_view what) {
  fail(node.source(), path,
       "expected " + std::string(what) + ", got " +
           std::string(type_name(node)));
}

std::string values(std::size_t n) {
  return std::to_string(n) + (n == 1 ? " value" : " values");
}

/// Throws if `value` is below `minimum`; `what` is "a number" or "an
/// integer".
void check_minimum(double value, const Minimum& minimum, const toml::node& node,
                   const KeyPath& path, std::string_view what) {
  if (minimum.exclusive ? value > minimum.value : value >= minimum.value) {
    return;
  }
  std::ostringstream message;
  message << "expected " << what << (minimum.exclusive ? " > " : " >= ")
          << minimum.value << ", got " << value;
  fail(node.source(), path, message.str());
}

std::string join(const std::vector<std::string>& items) {
  std::string out;
  for (const std::string& item : items) {
    out += (out.empty() ? "" : ", ") + item;
  }
  return out;
}

struct Entry {
  ParseFunction parse;
  std::any build;
};

struct Registry {
  std::mutex mutex;
  std::map<std::string, std::map<std::string, Entry, std::less<>>, std::less<>>
      families;
};

Registry& registry() {
  static Registry instance;
  return instance;
}

/// The parser of `type`, or nullptr; and the known types of `family`.
ParseFunction find_type(std::string_view family, std::string_view type,
                        std::vector<std::string>& known) {
  Registry& r = registry();
  std::lock_guard<std::mutex> lock(r.mutex);
  const auto types = r.families.find(family);
  if (types == r.families.end()) return nullptr;
  for (const auto& entry : types->second) known.push_back(entry.first);
  const auto found = types->second.find(type);
  return found == types->second.end() ? nullptr : found->second.parse;
}

}  // namespace

void fail(const toml::source_region& source, const KeyPath& path,
          std::string_view message) {
  std::ostringstream out;
  out << (source.path ? *source.path : "<unknown>") << ':' << source.begin.line
      << ':' << source.begin.column << ": ";
  if (!path.str().empty()) out << path.str() << ": ";
  out << message;
  throw ParseError(out.str());
}

void check_keys(const toml::table& table, const KeyPath& path,
                std::initializer_list<std::string_view> keys,
                const std::vector<std::string_view>& parent_keys) {
  for (auto&& [key, value] : table) {
    const auto known = [&key = key](const auto& list) {
      return std::find(list.begin(), list.end(), key.str()) != list.end();
    };
    if (known(keys) || known(parent_keys)) continue;
    std::vector<std::string> names(parent_keys.begin(), parent_keys.end());
    names.insert(names.end(), keys.begin(), keys.end());
    std::sort(names.begin(), names.end());
    fail(key.source(), path / key.str(),
         names.empty() ? "unknown key (this table has no keys)"
                       : "unknown key (known keys: " + join(names) + ")");
  }
}

const toml::node& require(const toml::table& table, std::string_view key,
                          const KeyPath& path) {
  const toml::node* node = table.get(key);
  if (node == nullptr)
    fail(table.source(), path / key, "missing mandatory key");
  return *node;
}

const toml::table& read_table(const toml::node& node, const KeyPath& path) {
  if (!node.is_table()) expected(node, path, "a table");
  return *node.as_table();
}

const toml::array& read_array(const toml::node& node, const KeyPath& path,
                              std::size_t min_items, std::size_t max_items) {
  if (!node.is_array()) expected(node, path, "an array");
  const toml::array& array = *node.as_array();
  const std::size_t n = array.size();
  const std::string got = ", got " + std::to_string(n);
  if (min_items == max_items && n != min_items) {
    fail(node.source(), path, "expected " + values(min_items) + got);
  }
  if (n < min_items) {
    fail(node.source(), path, "expected at least " + values(min_items) + got);
  }
  if (n > max_items) {
    fail(node.source(), path, "expected at most " + values(max_items) + got);
  }
  return array;
}

double read_number(const toml::node& node, const KeyPath& path,
                   const Minimum& minimum) {
  double number = 0.0;
  // A JSON Schema "number" includes integers: `weight = 1` is valid.
  if (const auto* value = node.as_floating_point()) {
    number = value->get();
  } else if (const auto* value = node.as_integer()) {
    number = static_cast<double>(value->get());
  } else {
    expected(node, path, "a number");
  }
  // inf and -inf are bounds; nan is no number.
  if (std::isnan(number))
    fail(node.source(), path, "expected a number, got nan");
  check_minimum(number, minimum, node, path, "a number");
  return number;
}

int read_integer(const toml::node& node, const KeyPath& path,
                 const Minimum& minimum) {
  const auto* value = node.as_integer();
  if (value == nullptr) expected(node, path, "an integer");
  if (value->get() < std::numeric_limits<int>::min() ||
      value->get() > std::numeric_limits<int>::max()) {
    fail(node.source(), path, "integer out of range");
  }
  check_minimum(static_cast<double>(value->get()), minimum, node, path,
                "an integer");
  return static_cast<int>(value->get());
}

bool read_boolean(const toml::node& node, const KeyPath& path) {
  const auto* value = node.as_boolean();
  if (value == nullptr) expected(node, path, "a boolean");
  return value->get();
}

std::string read_string(const toml::node& node, const KeyPath& path) {
  const auto* value = node.as_string();
  if (value == nullptr) expected(node, path, "a string");
  return value->get();
}

std::string read_enum(const toml::node& node, const KeyPath& path,
                      std::initializer_list<std::string_view> values) {
  std::string value = read_string(node, path);
  if (std::find(values.begin(), values.end(), value) != values.end()) {
    return value;
  }
  std::vector<std::string> quoted;
  for (std::string_view v : values)
    quoted.push_back("\"" + std::string(v) + "\"");
  fail(node.source(), path,
       "expected one of " + join(quoted) + ", got \"" + value + "\"");
}

Eigen::VectorXd read_vector(const toml::node& node, const KeyPath& path,
                            std::size_t min_items, std::size_t max_items,
                            const Minimum& minimum) {
  const toml::array& array = read_array(node, path, min_items, max_items);
  Eigen::VectorXd vector(static_cast<Eigen::Index>(array.size()));
  for (std::size_t i = 0; i < array.size(); ++i) {
    vector[static_cast<Eigen::Index>(i)] =
        read_number(array[i], path[i], minimum);
  }
  return vector;
}

std::variant<double, Eigen::VectorXd> read_scalar_or_vector(
    const toml::node& node, const KeyPath& path, const Minimum& minimum) {
  if (node.is_array()) return read_vector(node, path, 0, kUnbounded, minimum);
  if (node.is_number()) return read_number(node, path, minimum);
  expected(node, path, "a number or an array of numbers");
}

Eigen::Quaterniond read_quaternion(const toml::node& node,
                                   const KeyPath& path) {
  const Eigen::VectorXd q = read_vector(node, path, 4, 4);
  // Hand-written quaternions have a few digits: accept a small error, then
  // normalize. A larger one is a typo.
  if (std::abs(q.norm() - 1.0) > 1e-3) {
    fail(node.source(), path,
         "expected a unit quaternion [x, y, z, w], got norm " +
             std::to_string(q.norm()));
  }
  return Eigen::Quaterniond(q[3], q[0], q[1], q[2]).normalized();
}

pinocchio::Motion read_motion(const toml::node& node, const KeyPath& path) {
  const Eigen::Matrix<double, 6, 1> twist = read_vector(node, path, 6, 6);
  return pinocchio::Motion(twist);
}

pinocchio::SE3 read_pose(const toml::node& node, const KeyPath& path) {
  const toml::table& table = read_table(node, path);
  check_keys(table, path, {"translation", "quaternion"}, {});
  pinocchio::SE3 pose = pinocchio::SE3::Identity();
  if (const toml::node* value = table.get("translation")) {
    pose.translation() = read_vector(*value, path / "translation", 3, 3);
  }
  if (const toml::node* value = table.get("quaternion")) {
    pose.rotation() =
        read_quaternion(*value, path / "quaternion").toRotationMatrix();
  }
  return pose;
}

TypedSpec read_typed(const toml::table& table, std::string_view family,
                     const KeyPath& path,
                     const std::vector<std::string_view>& parent_keys,
                     std::string_view default_type) {
  TypedSpec typed;
  const toml::node* type = table.get("type");
  typed.type = type != nullptr ? read_string(*type, path / "type")
                               : std::string(default_type);
  std::vector<std::string> known;
  const ParseFunction parse = find_type(family, typed.type, known);
  if (parse == nullptr) {
    const std::string types = known.empty() ? "none" : join(known);
    if (type == nullptr) {
      fail(table.source(), path / "type",
           "missing mandatory key (" + std::string(family) +
               " types: " + types + ")");
    }
    fail(type->source(), path / "type",
         "unknown " + std::string(family) + " type \"" + typed.type +
             "\" (known: " + types + ")");
  }
  std::vector<std::string_view> keys = parent_keys;
  keys.push_back("type");
  typed.spec = parse(table, path, keys);
  typed.path = path;
  typed.position = table.source().begin;
  return typed;
}

TypedSpec default_typed(const toml::table& parent, std::string_view family,
                        std::string_view type, const KeyPath& path) {
  toml::table table{{"type", type}};
  TypedSpec typed = read_typed(table, family, path);
  typed.position = parent.source().begin;
  return typed;
}

void register_type(std::string_view family, std::string_view type,
                   ParseFunction parse, std::any build) {
  if (std::find(kFamilies.begin(), kFamilies.end(), family) ==
      kFamilies.end()) {
    const std::vector<std::string> names(kFamilies.begin(), kFamilies.end());
    throw std::logic_error("crocoddyl-toml: unknown family \"" +
                           std::string(family) +
                           "\" (families: " + join(names) + ")");
  }
  Registry& r = registry();
  std::lock_guard<std::mutex> lock(r.mutex);
  auto& types = r.families[std::string(family)];
  if (!types.emplace(std::string(type), Entry{parse, std::move(build)})
           .second) {
    throw std::logic_error("crocoddyl-toml: the " + std::string(family) +
                           " type \"" + std::string(type) +
                           "\" is registered twice");
  }
}

const std::any& find_build(std::string_view family, std::string_view type) {
  Registry& r = registry();
  std::lock_guard<std::mutex> lock(r.mutex);
  const auto types = r.families.find(family);
  if (types != r.families.end()) {
    const auto found = types->second.find(type);
    // Entries are never removed: the reference outlives the lock.
    if (found != types->second.end()) return found->second.build;
  }
  throw std::logic_error("crocoddyl-toml: the " + std::string(family) +
                         " type \"" + std::string(type) +
                         "\" is not registered");
}

}  // namespace detail

}  // namespace crocoddyl_toml
