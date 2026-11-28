#!/usr/bin/env python3
"""Generate C++ structs, parsers and registration from crocoddyl-toml schemas.

Each schema file describes one struct. A file given with a family
(--schema residual=schemas/residual/state.schema.json) is a type of that
family, chosen in TOML files by the `type` key. A file given with an empty
family (--schema =schemas/model.schema.json) describes the file structure
(models, cost items, ...).

For the target, the generator writes into --output-dir:
- include/<target>/<family>/<type>.hpp and src/<family>/<type>.cpp for each
  type, include/<target>/<name>.hpp and src/<name>.cpp for each structural
  schema;
- include/<target>/types.hpp and src/types.cpp: register_<target>_types();
- <target>.schema.json: the JSON Schema of a whole file, for editors.

--known schemas are compiled elsewhere (crocoddyl-toml's own, seen from a
downstream target); they only enter the editor schema.

Python standard library only, so that it runs at build time everywhere.
"""

import argparse
import json
import math
import re
import sys
from pathlib import Path

BASE_TARGET = "crocoddyl-toml"
# Generated code may live in another namespace (a downstream target).
LIB = "crocoddyl_toml::"
DETAIL = LIB + "detail::"

# The JSON Schema subset of crocoddyl_toml.md, plus `$ref` (a struct defined
# by another structural schema) and `x-family` (a table holding one type of a
# family).
KEYWORDS = {
    "type",
    "properties",
    "required",
    "default",
    "enum",
    "items",
    "minItems",
    "maxItems",
    "minimum",
    "exclusiveMinimum",
    "description",
    "additionalProperties",
    "$ref",
    "x-size",
    "x-scalar-broadcast",
    "x-cpp-type",
    "x-family",
}
SIZES = {"nx", "ndx", "nv", "nu", "nr"}
# Fixed: a library adds types to these families, never new families. For each,
# what a type's build function returns and receives (crocoddyl-toml/build.hpp).
FAMILIES = {
    "dynamics": ("crocoddyl::DifferentialActionModelAbstract", "DynamicsArgs"),
    "integrator": ("crocoddyl::ActionModelAbstract", "IntegratorArgs"),
    "actuation": ("crocoddyl::ActuationModelAbstract", "ActuationArgs"),
    "residual": ("crocoddyl::ResidualModelAbstract", "ResidualArgs"),
    "activation": ("crocoddyl::ActivationModelAbstract", "ActivationArgs"),
    "constraint": ("crocoddyl::ConstraintModelAbstract", "ConstraintArgs"),
}
# x-cpp-type values the parser reads: JSON type, number of items, kind.
CPP_TYPES = {
    "pinocchio::SE3": ("object", None, "pose"),
    "Eigen::Quaterniond": ("array", 4, "quaternion"),
    "pinocchio::Motion": ("array", 6, "motion"),
}
# JSON has no infinity: a number's default may be the TOML spelling instead.
INFINITIES = {
    "inf": "std::numeric_limits<double>::infinity()",
    "-inf": "-std::numeric_limits<double>::infinity()",
}
NUMBER_ITEMS = {"type": "number"}
# Lower bounds, on a number or integer, or on the items of a number array.
BOUNDS = {"minimum", "exclusiveMinimum"}


class SchemaError(Exception):
    """An error in a schema file, reported with the file and the key path."""


class Schema:
    """One schema file: a struct, and a type if it has a family."""

    def __init__(self, family, path):
        self.family = family
        self.path = Path(path).resolve()
        if not self.path.name.endswith(".schema.json"):
            self.fail("", "the file name must end with .schema.json")
        self.name = self.path.name[: -len(".schema.json")]
        if family and family not in FAMILIES:
            self.fail(
                "", f"unknown family {family!r} (families: {', '.join(FAMILIES)})"
            )
        if not re.fullmatch(r"[a-z][a-z0-9_]*", self.name):
            self.fail("", f"name {self.name!r} is not snake_case")
        try:
            self.data = json.loads(self.path.read_text())
        except (OSError, ValueError) as error:
            self.fail("", str(error))
        self.struct = camel(self.name) + camel(family) + "Spec"
        self.where = f"{family}/{self.name}" if family else self.name

    def fail(self, key_path, message):
        raise SchemaError(f"{self.path}: {key_path or '(root)'}: {message}")


def camel(snake):
    return "".join(part.capitalize() for part in snake.split("_"))


def identifier(target):
    return re.sub(r"[^A-Za-z0-9_]", "_", target)


def cpp_string(text):
    return json.dumps(text)


def cpp_double(value):
    return INFINITIES[value] if isinstance(value, str) else repr(float(value))


def cpp_vector(values, fixed_type=None):
    """An Eigen vector literal: Eigen::VectorXd, or `fixed_type` if given."""
    if not values:
        return "Eigen::VectorXd()"
    construct = f"{fixed_type}()" if fixed_type else f"Eigen::VectorXd({len(values)})"
    items = ", ".join(cpp_double(v) for v in values)
    return f"({construct} << {items}).finished()"


def cpp_quaternion(q):
    # Eigen's constructor takes w first; files write it last.
    return f"Eigen::Quaterniond({', '.join(cpp_double(v) for v in (q[3], *q[:3]))})"


def is_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def is_numbers(value, size=None):
    return (
        isinstance(value, list)
        and all(is_number(v) for v in value)
        and (size is None or len(value) == size)
    )


def check_keywords(schema, key_path, data):
    if not isinstance(data, dict):
        schema.fail(key_path, "must be a JSON object")
    for key in data:
        if key not in KEYWORDS:
            schema.fail(key_path, f"keyword {key!r} is not in the supported subset")


# --- Validation and C++ types --------------------------------------------------


class Property:
    """One key of a struct: its kind, C++ type and default."""

    def __init__(self, schema, key_path, name, data, required, schemas):
        self.schema = schema
        self.key_path = key_path
        self.name = name
        self.data = data
        self.required = required
        check_keywords(schema, key_path, data)
        if not isinstance(data.get("description", ""), str):
            self.fail("description must be a string")
        if required and "default" in data:
            self.fail("a required key cannot have a default")
        self.ref = None
        self.minimum = None
        self.kind = self.classify(schemas)
        if "default" in data and not self.default_is_valid(data["default"]):
            self.fail(f"invalid default {json.dumps(data['default'])}")

    def fail(self, message):
        self.schema.fail(self.key_path, message)

    def allow(self, keys, data=None):
        extra = sorted(set(self.data if data is None else data) - keys)
        if extra:
            self.fail(f"{', '.join(extra)} not allowed here")

    def classify(self, schemas):
        data = self.data
        common = {"type", "description", "default"}
        if "$ref" in data:
            self.allow({"$ref", "description"})
            self.ref = resolve(self, data["$ref"], schemas)
            self.cpp = self.ref.struct
            return "ref"
        if "x-family" in data:
            self.allow({"x-family", "description", "default"})
            self.family = data["x-family"]
            self.cpp = LIB + "TypedSpec"
            return "typed"
        kind = data.get("type")
        if "x-cpp-type" in data:
            return self.classify_cpp_type(data["x-cpp-type"], kind)
        if kind == "object":
            value = data.get("additionalProperties")
            if not isinstance(value, dict) or set(value) != {"$ref"}:
                self.fail(
                    "an object needs x-family, x-cpp-type or, for a table of "
                    'named items, additionalProperties: {"$ref": ...}'
                )
            self.allow(common | {"additionalProperties"})
            self.ref = resolve(self, value["$ref"], schemas)
            self.cpp = f"std::map<std::string, {self.ref.struct}, std::less<>>"
            return "map"
        if kind == "array":
            return self.classify_array(schemas)
        if kind in ("number", "integer"):
            self.allow(common | BOUNDS)
            self.minimum = self.read_minimum(data, self.key_path)
            self.cpp = "double" if kind == "number" else "int"
            return kind
        if kind == "string":
            self.allow(common | {"enum"})
            enum = data.get("enum", ["-"])
            if not enum or not all(isinstance(v, str) for v in enum):
                self.fail("enum must be a non-empty list of strings")
            self.cpp = "std::string"
            return "string"
        if kind != "boolean":
            self.fail(f"unsupported type {kind!r}")
        self.allow(common)
        self.cpp = "bool"
        return kind

    def classify_cpp_type(self, cpp_type, kind):
        json_type, size, cpp_kind = CPP_TYPES.get(cpp_type, (None, None, None))
        if json_type is None or json_type != kind:
            self.fail(f"unsupported x-cpp-type {cpp_type!r} for type {kind!r}")
        self.cpp = cpp_type
        if cpp_kind != "pose":
            self.allow(
                {"type", "description", "default", "items", "x-cpp-type"}
                | {"minItems", "maxItems"}
            )
            if self.data.get("items") != NUMBER_ITEMS or self.bounds() != (size, size):
                self.fail(
                    f"{cpp_type} needs {size} numbers (minItems = maxItems = {size})"
                )
            return cpp_kind
        self.allow(
            {"type", "description", "default", "x-cpp-type"}
            | {"properties", "additionalProperties"}
        )
        if self.data.get("additionalProperties") is not False:
            self.fail("additionalProperties must be false")
        properties = self.data.get("properties", {})
        if list(properties) != ["translation", "quaternion"]:
            self.fail("pinocchio::SE3 has the properties translation, quaternion")
        for name, size in (("translation", 3), ("quaternion", 4)):
            sub = Property(
                self.schema,
                f"{self.key_path}.properties.{name}",
                name,
                properties[name],
                False,
                {},
            )
            if sub.kind != "vector" or sub.bounds() != (size, size):
                sub.fail(f"must be an array of {size} numbers")
        return "pose"

    def classify_array(self, schemas):
        data = self.data
        items = data.get("items")
        if isinstance(items, dict) and "$ref" in items:
            self.allow({"type", "description", "items", "minItems", "maxItems"})
            self.allow({"$ref"}, items)
            self.ref = resolve(self, items["$ref"], schemas)
            self.cpp = f"std::vector<{self.ref.struct}>"
            self.bounds()
            return "list"
        if not (
            isinstance(items, dict)
            and items.get("type") == "number"
            and set(items) <= {"type"} | BOUNDS
        ):
            self.fail(
                'items must be {"type": "number"} (with minimum or '
                'exclusiveMinimum) or {"$ref": ...}'
            )
        self.minimum = self.read_minimum(items, f"{self.key_path}.items")
        self.allow(
            {"type", "description", "default", "items", "minItems", "maxItems"}
            | {"x-size", "x-scalar-broadcast"}
        )
        self.bounds()
        size = data.get("x-size")
        if size is not None and size not in SIZES:
            self.fail(f"x-size must be one of {', '.join(sorted(SIZES))}")
        if size is not None and self.bounds() != (None, None):
            self.fail("x-size excludes minItems and maxItems")
        if "x-scalar-broadcast" in data:
            if data["x-scalar-broadcast"] is not True or size is None:
                self.fail("x-scalar-broadcast must be true, with x-size")
            self.cpp = "std::variant<double, Eigen::VectorXd>"
            return "broadcast"
        self.cpp = "Eigen::VectorXd"
        return "vector"

    def read_minimum(self, data, key_path):
        """(value, exclusive) from minimum or exclusiveMinimum, or None."""
        given = [key for key in ("minimum", "exclusiveMinimum") if key in data]
        if not given:
            return None
        if len(given) > 1:
            self.schema.fail(
                key_path, "minimum and exclusiveMinimum exclude each other"
            )
        value = data[given[0]]
        if not is_number(value):
            self.schema.fail(key_path, f"{given[0]} must be a finite number")
        return value, given[0] == "exclusiveMinimum"

    def above_minimum(self, value):
        """Whether a number (or "inf", "-inf") satisfies the lower bound."""
        if self.minimum is None:
            return True
        bound, exclusive = self.minimum
        # float() also reads the defaults "inf" and "-inf".
        return float(value) > bound if exclusive else float(value) >= bound

    def bounds(self):
        values = tuple(self.data.get(key) for key in ("minItems", "maxItems"))
        for value in values:
            if value is not None and (type(value) is not int or value < 0):
                self.fail("minItems and maxItems must be non-negative integers")
        return values

    def default_is_valid(self, value):
        low, high = self.bounds() if self.data.get("type") == "array" else (None, None)
        check = {
            "number": lambda v: is_number(v) or v in INFINITIES,
            "integer": lambda v: type(v) is int,
            "boolean": lambda v: type(v) is bool,
            "string": lambda v: isinstance(v, str) and v in self.data.get("enum", [v]),
            "vector": lambda v: (
                is_numbers(v)
                and (low is None or len(v) >= low)
                and (high is None or len(v) <= high)
            ),
            "broadcast": lambda v: is_numbers(v) or is_number(v) or v in INFINITIES,
            "quaternion": lambda v: is_numbers(v, 4) and any(v),
            "motion": lambda v: is_numbers(v, 6),
            "pose": lambda v: (
                isinstance(v, dict)
                and list(v) == ["translation", "quaternion"]
                and is_numbers(v["translation"], 3)
                and is_numbers(v["quaternion"], 4)
                and any(v["quaternion"])
            ),
            "map": lambda v: v == {},
            "typed": lambda v: isinstance(v, dict) and list(v) == ["type"],
        }.get(self.kind)
        if check is None or not check(value):
            return False
        return all(
            map(self.above_minimum, value if isinstance(value, list) else [value])
        )

    # --- C++ ---

    def field_type(self):
        optional = not self.required and "default" not in self.data
        if optional and self.kind not in ("map", "list"):
            return f"std::optional<{self.cpp}>"
        return self.cpp

    def initializer(self):
        if "default" not in self.data:
            scalar = self.kind in ("number", "integer", "boolean")
            return "{}" if self.required and scalar else ""
        value = self.data["default"]
        kind = self.kind
        if kind in ("number", "broadcast") and not isinstance(value, list):
            return f" = {cpp_double(value)}"
        if kind == "integer":
            return f" = {value}"
        if kind == "boolean":
            return f" = {'true' if value else 'false'}"
        if kind == "string":
            return f" = {cpp_string(value)}"
        if kind in ("vector", "broadcast"):
            return f" = {cpp_vector(value)}"
        if kind == "quaternion":
            return f" = {cpp_quaternion(value)}"
        if kind == "motion":
            return f" = pinocchio::Motion({cpp_vector(value, 'Eigen::Matrix<double, 6, 1>')})"
        if kind == "pose":
            rotation = cpp_quaternion(value["quaternion"]) + ".toRotationMatrix()"
            translation = cpp_vector(value["translation"], "Eigen::Vector3d")
            return f" = pinocchio::SE3({rotation}, {translation})"
        return ""  # map: empty; typed: set by parse

    def reader(self, node, path):
        """The C++ expression that reads this key from `node` at `path`."""
        kind = self.kind
        if kind == "ref":
            return f"{self.cpp}::parse({DETAIL}read_table({node}, {path}), {path})"
        if kind == "typed":
            table = f"{DETAIL}read_table({node}, {path})"
            return f'{DETAIL}read_typed({table}, "{self.family}", {path})'
        if kind == "map":
            return f"{DETAIL}read_map<{self.ref.struct}>({node}, {path})"
        low, high = self.bounds() if self.data.get("type") == "array" else (None, None)
        bounds = ""
        if (low, high) != (None, None):
            bounds = (
                f", {low or 0}, {DETAIL}kUnbounded"
                if high is None
                else f", {low or 0}, {high}"
            )
        minimum = ""
        if self.minimum is not None:
            value, exclusive = self.minimum
            minimum = (
                f", {DETAIL}Minimum{{{cpp_double(value)}, "
                f"{'true' if exclusive else 'false'}}}"
            )
        if kind == "list":
            return f"{DETAIL}read_list<{self.ref.struct}>({node}, {path}{bounds})"
        if kind == "vector":
            if minimum and not bounds:
                bounds = f", 0, {DETAIL}kUnbounded"
            return f"{DETAIL}read_vector({node}, {path}{bounds}{minimum})"
        if kind == "string" and "enum" in self.data:
            values = ", ".join(cpp_string(v) for v in self.data["enum"])
            return f"{DETAIL}read_enum({node}, {path}, {{{values}}})"
        function = {
            "number": "read_number",
            "integer": "read_integer",
            "boolean": "read_boolean",
            "string": "read_string",
            "broadcast": "read_scalar_or_vector",
            "quaternion": "read_quaternion",
            "motion": "read_motion",
            "pose": "read_pose",
        }[kind]
        return f"{DETAIL}{function}({node}, {path}{minimum})"


def resolve(prop, ref, schemas):
    target = (prop.schema.path.parent / ref).resolve()
    for other in schemas.values():
        if other.path == target and not other.family:
            return other
    prop.fail(f"$ref {ref!r} is not one of the structural schemas given")


class Struct:
    """A validated schema: its properties, and its family if it is a type."""

    def __init__(self, schema, schemas):
        self.schema = schema
        data = schema.data
        check_keywords(schema, "", data)
        allowed = {"type", "description", "properties", "required"}
        allowed |= {"additionalProperties", "x-family"}
        extra = sorted(set(data) - allowed)
        if extra:
            schema.fail("", f"{', '.join(extra)} not allowed at the root")
        if data.get("type") != "object":
            schema.fail("type", 'must be "object"')
        if data.get("additionalProperties") is not False:
            schema.fail("additionalProperties", "must be false")
        properties = data.get("properties", {})
        required = data.get("required", [])
        if not isinstance(properties, dict):
            schema.fail("properties", "must be a JSON object")
        if not isinstance(required, list) or not set(required) <= set(properties):
            schema.fail("required", "must list keys of properties")
        # A structural schema with x-family is a table holding one type of the
        # family plus its own keys (a constraint item: the type's keys and
        # `active`). Its `type` property documents the `type` key and may give
        # the default type.
        self.family = data.get("x-family")
        self.default_type = ""
        if self.family is not None:
            if schema.family:
                schema.fail("x-family", "only structural schemas have it at the root")
            type_data = properties.get("type", {})
            check_keywords(schema, "properties.type", type_data)
            if set(type_data) - {"type", "description", "default"} or (
                type_data.get("type", "string") != "string"
                or not isinstance(type_data.get("default", ""), str)
            ):
                schema.fail("properties.type", "must be a string, with a default type")
            self.default_type = type_data.get("default", "")
            properties = {k: v for k, v in properties.items() if k != "type"}
        elif "type" in properties:
            schema.fail("properties.type", "`type` is reserved: it selects a type")
        self.properties = [
            Property(
                schema, f"properties.{name}", name, value, name in required, schemas
            )
            for name, value in properties.items()
        ]


def check_families(structs):
    """Every family used has types, and every default type exists."""
    types = {}
    for s in structs:
        if s.schema.family:
            types.setdefault(s.schema.family, set()).add(s.schema.name)
    for s in structs:
        uses = [
            (p, p.family, p.data.get("default", {}).get("type"))
            for p in s.properties
            if p.kind == "typed"
        ]
        if s.family is not None:
            uses.append((None, s.family, s.default_type or None))
        for prop, family, default_type in uses:
            fail = prop.fail if prop else lambda m: s.schema.fail("x-family", m)
            if family not in types:
                fail(f"no type of family {family!r} is given")
            if default_type is not None and default_type not in types[family]:
                fail(f"default type {default_type!r} is not a {family} type")


# --- C++ output ----------------------------------------------------------------


def banner(source):
    return f"// Generated by crocoddyl_toml_generate.py from {source}. Do not edit.\n"


def doc_comment(text, indent):
    return "".join(f"{indent}/// {line}\n" for line in text.splitlines())


def header_path(target, schema):
    return f"{target}/{schema.where}.hpp"


def generate_header(target, struct):
    schema = struct.schema
    includes = {f"{BASE_TARGET}/spec.hpp"}
    if schema.family:
        includes.add(f"{BASE_TARGET}/build.hpp")
    includes |= {header_path(target, p.ref) for p in struct.properties if p.ref}
    out = [banner(f"{schema.where}.schema.json"), "#pragma once\n\n"]
    out += [f'#include "{include}"\n' for include in sorted(includes)]
    out.append(f"\nnamespace {identifier(target)} {{\n\n")
    description = schema.data.get("description", "")
    if schema.family:
        description += f'\n\nThe {schema.family} type "{schema.name}".'
    out.append(doc_comment(description, ""))
    out.append(f"struct {schema.struct} {{\n")
    if struct.family is not None:
        out.append(
            f"  /// The {struct.family}: its type and the struct of that type.\n"
        )
        out.append(f"  {LIB}TypedSpec {struct.family};\n")
    for p in struct.properties:
        out.append(doc_comment(p.data.get("description", ""), "  "))
        out.append(f"  {p.field_type()} {p.name}{p.initializer()};\n")
    out.append(
        "\n  /// Reads `table` strictly: an unknown key, a wrong type or size, or a"
        "\n  /// missing mandatory key throws ParseError. `parent_keys` are keys of"
        "\n  /// the same table that the caller reads (a family's `type`).\n"
        f"  static {schema.struct} parse(\n"
        f"      const toml::table& table, const {LIB}KeyPath& path,\n"
        "      const std::vector<std::string_view>& parent_keys = {});\n"
        "};\n"
    )
    if schema.family:
        model, args = FAMILIES[schema.family]
        out.append(
            f'\n/// Builds the {schema.family} "{schema.name}". Written by hand, in the\n'
            f"/// sources of {target}; registered with the type.\n"
            f"std::shared_ptr<{model}> build(\n"
            f"    const {schema.struct}& spec, const {LIB}{args}& args,\n"
            f"    const {LIB}Where& where);\n"
        )
    out.append(f"\n}}  // namespace {identifier(target)}\n")
    return "".join(out)


def generate_source(target, struct):
    schema = struct.schema
    names = ", ".join(cpp_string(p.name) for p in struct.properties)
    out = [
        banner(f"{schema.where}.schema.json"),
        f'#include "{header_path(target, schema)}"\n\n',
        f'#include "{BASE_TARGET}/detail/parse.hpp"\n\n',
        f"namespace {identifier(target)} {{\n\n",
        f"{schema.struct} {schema.struct}::parse(\n",
        f"    const toml::table& table, const {LIB}KeyPath& path,\n",
        "    const std::vector<std::string_view>& parent_keys) {\n",
        f"  {schema.struct} spec;\n",
    ]
    if struct.family is None:
        out.append(f"  {DETAIL}check_keys(table, path, {{{names}}}, parent_keys);\n")
    else:
        # The type's parse checks the keys of the whole table, ours included.
        out += [
            "  std::vector<std::string_view> keys = parent_keys;\n",
            f"  keys.insert(keys.end(), {{{names}}});\n",
            f"  spec.{struct.family} = {DETAIL}read_typed(\n",
            f'      table, "{struct.family}", path, keys, {cpp_string(struct.default_type)});\n',
        ]
    for p in struct.properties:
        key = cpp_string(p.name)
        path = f"path / {key}"
        if p.required:
            out += [
                "  {\n",
                f"    const toml::node& node = {DETAIL}require(table, {key}, path);\n",
                f"    spec.{p.name} = {p.reader('node', path)};\n",
                "  }\n",
            ]
            continue
        out += [
            f"  if (const toml::node* node = table.get({key})) {{\n",
            f"    spec.{p.name} = {p.reader('*node', path)};\n",
        ]
        if p.kind == "typed" and "default" in p.data:
            default_type = cpp_string(p.data["default"]["type"])
            out += [
                "  } else {\n",
                f"    spec.{p.name} = {DETAIL}default_typed(\n",
                f'        table, "{p.family}", {default_type}, {path});\n',
            ]
        out.append("  }\n")
    out.append("  return spec;\n}\n")
    out.append(f"\n}}  // namespace {identifier(target)}\n")
    return "".join(out)


def generate_registration(target, structs):
    ident = identifier(target)
    header = [banner("the schemas of " + target), "#pragma once\n\n"]
    header += [f'#include "{header_path(target, s.schema)}"\n' for s in structs]
    header += [
        f"\nnamespace {ident} {{\n\n",
        f"/// Registers the types of {target}, so that load_file and load_string\n",
        "/// read them. Idempotent. Call it before loading a file.\n",
        f"void register_{ident}_types();\n",
        f"\n}}  // namespace {ident}\n",
    ]
    source = [
        banner("the schemas of " + target),
        "#include <mutex>\n\n",
        f'#include "{target}/types.hpp"\n',
        f'#include "{BASE_TARGET}/detail/parse.hpp"\n',
    ]
    if target != BASE_TARGET:
        source.append(f'#include "{BASE_TARGET}/types.hpp"\n')
    source += [
        f"\nnamespace {ident} {{\n\n",
        f"void register_{ident}_types() {{\n",
        "  static std::once_flag once;\n",
        "  std::call_once(once, [] {\n",
    ]
    if target != BASE_TARGET:
        # The built-in types first, so that reusing one of their names throws.
        source.append(f"    {LIB}register_{identifier(BASE_TARGET)}_types();\n")
    for s in structs:
        if s.schema.family:
            model, args = FAMILIES[s.schema.family]
            source += [
                f"    {DETAIL}register_type(\n",
                f'        "{s.schema.family}", "{s.schema.name}",\n',
                f"        &{DETAIL}parse_as<{s.schema.struct}>,\n",
                f"        {DETAIL}erase_build<{s.schema.struct}, {model},\n",
                f"                            {LIB}{args}>(&build));\n",
            ]
    source += ["  });\n}\n", f"\n}}  // namespace {ident}\n"]
    return "".join(header), "".join(source)


# --- Editor schema -------------------------------------------------------------


def editor_property(prop):
    """The JSON Schema of one key, for editors (taplo, Even Better TOML)."""
    data = prop.data
    out = {"description": data["description"]} if "description" in data else {}
    kind = prop.kind
    if kind in ("ref", "typed"):
        name = prop.ref.struct if kind == "ref" else f"family.{prop.family}"
        out["allOf"] = [{"$ref": f"#/definitions/{name}"}]
    elif kind == "map":
        out["type"] = "object"
        out["additionalProperties"] = {"$ref": f"#/definitions/{prop.ref.struct}"}
    elif kind == "list":
        out["type"] = "array"
        out["items"] = {"$ref": f"#/definitions/{prop.ref.struct}"}
    elif kind == "pose":
        out["type"] = "object"
        out["properties"] = {
            name: editor_property(Property(prop.schema, "", name, sub, False, {}))
            for name, sub in data["properties"].items()
        }
        out["additionalProperties"] = False
    elif kind in ("vector", "broadcast", "quaternion", "motion"):
        # taplo reads TOML's inf and nan as null: a number may be null.
        out["type"] = ["array", "number", "null"] if kind == "broadcast" else "array"
        out["items"] = {"type": ["number", "null"], **editor_minimum(prop)}
        if kind == "broadcast":
            out.update(editor_minimum(prop))
    elif kind == "number":
        out["type"] = ["number", "null"]
        out.update(editor_minimum(prop))
    else:
        out["type"] = data["type"]
        out.update(editor_minimum(prop))
    for key in (
        "enum",
        "minItems",
        "maxItems",
        "default",
        "x-size",
        "x-scalar-broadcast",
    ):
        if key in data:
            out[key] = data[key]
    return out


def editor_minimum(prop):
    """The lower bound of a key, or of its items, as JSON Schema writes it."""
    if prop.minimum is None:
        return {}
    value, exclusive = prop.minimum
    return {"exclusiveMinimum" if exclusive else "minimum": value}


def editor_object(struct, type_property=None):
    """An object with the struct's keys, and `type` first if given."""
    out = {"type": "object"}
    if "description" in struct.schema.data:
        out["description"] = struct.schema.data["description"]
    out["properties"] = {"type": type_property} if type_property else {}
    out["properties"].update({p.name: editor_property(p) for p in struct.properties})
    required = [p.name for p in struct.properties if p.required]
    if type_property and "default" not in type_property:
        required.insert(0, "type")
    if required:
        out["required"] = required
    out["additionalProperties"] = False
    return out


def generate_editor_schema(target, structs):
    structural = {s.schema.name: s for s in structs if not s.schema.family}
    for name in ("model", "problem"):
        if name not in structural:
            raise SchemaError(f"the editor schema needs {name}.schema.json")
    families = {}
    for s in structs:
        if s.schema.family:
            families.setdefault(s.schema.family, []).append(s)
    definitions = {}
    for family, members in sorted(families.items()):
        variants = []
        for m in members:
            name = f"{family}.{m.schema.name}"
            type_property = {"description": f"{family} type", "enum": [m.schema.name]}
            definitions[name] = editor_object(m, type_property)
            variants.append({"$ref": f"#/definitions/{name}"})
        definitions[f"family.{family}"] = {"anyOf": variants}
    for s in structural.values():
        if s.family is None:
            definitions[s.schema.struct] = editor_object(s)
            continue
        # One variant per type, each with the type's keys and the struct's
        # own: additionalProperties only sees the keys of its own object.
        type_data = s.schema.data["properties"].get("type", {})
        own = editor_object(s)["properties"]
        variants = []
        for m in families[s.family]:
            type_property = {
                "description": type_data.get("description", f"{s.family} type")
            }
            type_property["enum"] = [m.schema.name]
            if m.schema.name == s.default_type:
                type_property["default"] = s.default_type
            variant = editor_object(m, type_property)
            variant["properties"] = {
                "type": type_property,
                **own,
                **{k: v for k, v in variant["properties"].items() if k != "type"},
            }
            variants.append(variant)
        definitions[s.schema.struct] = {
            "description": s.schema.data.get("description", ""),
            "anyOf": variants,
        }
    model = structural["model"].schema.struct
    problem = structural["problem"].schema.struct
    schema = {
        "$schema": "http://json-schema.org/draft-07/schema#",
        "title": target,
        "description": "An optimal control problem for crocoddyl, read by "
        "crocoddyl-toml. Other top-level tables belong to the application.",
        "type": "object",
        "properties": {
            "format": {
                "description": "Version of the file format.",
                "type": "integer",
                "enum": [1],
            },
            "models": {
                "description": "Action models, by name.",
                "type": "object",
                "additionalProperties": {"$ref": f"#/definitions/{model}"},
            },
            "problem": {
                "description": "A whole horizon, for users that do not build it.",
                "allOf": [{"$ref": f"#/definitions/{problem}"}],
            },
        },
        "required": ["format"],
        "additionalProperties": {
            "description": "Application table, returned untouched in Document::extra.",
            "type": "object",
        },
        "definitions": definitions,
    }
    return json.dumps(schema, indent=2) + "\n"


# --- Driver --------------------------------------------------------------------


def family_and_path(text):
    family, sep, path = text.partition("=")
    if not sep:
        raise argparse.ArgumentTypeError(f"expected FAMILY=PATH, got {text!r}")
    return family, path


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def generate(target, output_dir, own, known):
    schemas = {}
    for family, path in own + known:
        schema = Schema(family, path)
        key = (family, schema.name)
        if key in schemas:
            raise SchemaError(f"{path}: {schema.where} is given twice")
        schemas[key] = schema
    structs = {key: Struct(s, schemas) for key, s in sorted(schemas.items())}
    check_families(structs.values())
    own_keys = {(f, Schema(f, p).name) for f, p in own}
    generated = [s for key, s in structs.items() if key in own_keys]
    for struct in generated:
        for p in struct.properties:
            if p.ref and (p.ref.family, p.ref.name) not in own_keys:
                p.fail("$ref must name a schema generated for the same target")
    for struct in generated:
        where = struct.schema.where
        write(
            output_dir / "include" / target / f"{where}.hpp",
            generate_header(target, struct),
        )
        write(output_dir / "src" / f"{where}.cpp", generate_source(target, struct))
    header, source = generate_registration(target, generated)
    write(output_dir / "include" / target / "types.hpp", header)
    write(output_dir / "src" / "types.cpp", source)
    write(
        output_dir / f"{target}.schema.json",
        generate_editor_schema(target, list(structs.values())),
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--target", required=True)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--schema", action="append", default=[], type=family_and_path)
    parser.add_argument("--known", action="append", default=[], type=family_and_path)
    args = parser.parse_args(argv)
    try:
        generate(args.target, args.output_dir, args.schema, args.known)
    except SchemaError as error:
        print(f"crocoddyl_toml_generate.py: error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
