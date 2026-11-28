"""Tests of cmake/crocoddyl_toml_generate.py, run by ctest."""

import filecmp
import importlib.util
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
GENERATOR = ROOT / "cmake" / "crocoddyl_toml_generate.py"
SCHEMAS = ROOT / "schemas"

spec = importlib.util.spec_from_file_location("generate", GENERATOR)
generate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generate)


def builtins():
    """The built-in schemas, as (family, path): structural ones have no family."""
    pairs = [("", str(p)) for p in sorted(SCHEMAS.glob("*.schema.json"))]
    pairs += [(p.parent.name, str(p)) for p in sorted(SCHEMAS.glob("*/*.schema.json"))]
    return pairs


class Temp(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()


class BuiltIns(Temp):
    def test_every_schema_gives_a_header_and_a_source(self):
        generate.generate("crocoddyl-toml", self.dir, builtins(), [])
        for family, path in builtins():
            name = Path(path).name.replace(".schema.json", "")
            where = f"{family}/{name}" if family else name
            self.assertTrue(
                (self.dir / f"include/crocoddyl-toml/{where}.hpp").is_file()
            )
            self.assertTrue((self.dir / f"src/{where}.cpp").is_file())
        self.assertTrue((self.dir / "src/types.cpp").is_file())

    def test_output_is_deterministic(self):
        first, second = self.dir / "first", self.dir / "second"
        generate.generate("crocoddyl-toml", first, builtins(), [])
        generate.generate("crocoddyl-toml", second, list(reversed(builtins())), [])
        files = sorted(p.relative_to(first) for p in first.rglob("*") if p.is_file())
        self.assertEqual(
            files,
            sorted(p.relative_to(second) for p in second.rglob("*") if p.is_file()),
        )
        match, mismatch, errors = filecmp.cmpfiles(first, second, files, shallow=False)
        self.assertEqual((mismatch, errors), ([], []))

    def test_editor_schema_knows_every_type(self):
        generate.generate("crocoddyl-toml", self.dir, builtins(), [])
        schema = json.loads((self.dir / "crocoddyl-toml.schema.json").read_text())
        definitions = schema["definitions"]
        for family, path in builtins():
            if family:
                name = Path(path).name.replace(".schema.json", "")
                self.assertIn(f"{family}.{name}", definitions)
        residuals = [v["$ref"] for v in definitions["family.residual"]["anyOf"]]
        self.assertIn("#/definitions/residual.state", residuals)
        self.assertEqual(schema["properties"]["format"]["enum"], [1])


class Downstream(Temp):
    def run_sample(self):
        own = [("residual", str(HERE / "schemas/distance.schema.json"))]
        generate.generate("sample-lib", self.dir, own, builtins())
        return (self.dir / "include/sample-lib/residual/distance.hpp").read_text()

    def test_struct_fields_and_defaults(self):
        header = self.run_sample()
        self.assertIn("namespace sample_lib {", header)
        self.assertIn("struct DistanceResidualSpec {", header)
        self.assertIn("  Eigen::VectorXd frames;\n", header)
        self.assertIn("  double margin = 0.01;\n", header)
        self.assertIn("  std::optional<double> scale;\n", header)
        self.assertIn("  int steps = 3;\n", header)
        self.assertIn('  std::string mode = "exact";\n', header)
        self.assertIn(
            "  std::variant<double, Eigen::VectorXd> gains = "
            "(Eigen::VectorXd(2) << 1.0, 2.0).finished();\n",
            header,
        )

    def test_parser_reads_each_key(self):
        self.run_sample()
        source = (self.dir / "src/residual/distance.cpp").read_text()
        self.assertIn(
            'check_keys(table, path, {"frames", "margin", "scale", "steps", "mode", '
            '"gains"}, parent_keys);',
            source,
        )
        self.assertIn('read_vector(node, path / "frames", 2, 2)', source)
        self.assertIn('read_enum(*node, path / "mode", {"fast", "exact"})', source)

    def test_lower_bounds_are_checked_on_load(self):
        self.run_sample()
        source = (self.dir / "src/residual/distance.cpp").read_text()
        minimum = "crocoddyl_toml::detail::Minimum"
        self.assertIn(
            f'read_number(*node, path / "margin", {minimum}{{0.0, true}})', source
        )
        self.assertIn(
            f'read_integer(*node, path / "steps", {minimum}{{1.0, false}})', source
        )
        self.assertIn(
            f'read_scalar_or_vector(*node, path / "gains", {minimum}{{0.0, false}})',
            source,
        )

    def test_build_function_is_declared_and_registered(self):
        header = self.run_sample()
        self.assertIn(
            "std::shared_ptr<crocoddyl::ResidualModelAbstract> build(\n"
            "    const DistanceResidualSpec& spec, "
            "const crocoddyl_toml::ResidualArgs& args,\n"
            "    const crocoddyl_toml::Where& where);\n",
            header,
        )
        self.assertIn('#include "crocoddyl-toml/build.hpp"', header)
        source = (self.dir / "src/types.cpp").read_text()
        self.assertIn(
            "erase_build<DistanceResidualSpec, crocoddyl::ResidualModelAbstract,\n"
            "                            crocoddyl_toml::ResidualArgs>(&build)",
            source,
        )

    def test_registration_registers_the_built_ins_first(self):
        self.run_sample()
        source = (self.dir / "src/types.cpp").read_text()
        builtin = source.index("crocoddyl_toml::register_crocoddyl_toml_types();")
        own = source.index('"residual", "distance"')
        self.assertLess(builtin, own)
        self.assertIn("void register_sample_lib_types()", source)
        self.assertIn("std::call_once", source)

    def test_editor_schema_is_extended(self):
        self.run_sample()
        schema = json.loads((self.dir / "sample-lib.schema.json").read_text())
        residuals = [
            v["$ref"] for v in schema["definitions"]["family.residual"]["anyOf"]
        ]
        self.assertIn("#/definitions/residual.distance", residuals)
        self.assertIn("#/definitions/residual.state", residuals)
        distance = schema["definitions"]["residual.distance"]["properties"]
        self.assertEqual(distance["margin"]["exclusiveMinimum"], 0)
        self.assertEqual(distance["steps"]["minimum"], 1)
        # A broadcast scalar and each item of the array are bounded.
        self.assertEqual(distance["gains"]["minimum"], 0)
        self.assertEqual(distance["gains"]["items"]["minimum"], 0)
        # Only its own types are generated.
        self.assertFalse((self.dir / "src/residual/state.cpp").exists())


class Errors(Temp):
    """A schema outside the subset is rejected, naming the file and the key."""

    def check(self, schema, message, family="residual"):
        path = self.dir / "bad.schema.json"
        path.write_text(json.dumps(schema))
        with self.assertRaises(generate.SchemaError) as error:
            generate.generate(
                "sample", self.dir / "out", [(family, str(path))], builtins()
            )
        self.assertIn(str(path), str(error.exception))
        self.assertIn(message, str(error.exception))

    def schema(self, **properties):
        return {
            "type": "object",
            "properties": properties,
            "additionalProperties": False,
        }

    def test_unknown_keyword(self):
        self.check(
            self.schema(x={"type": "number", "maximum": 0}),
            "properties.x: keyword 'maximum' is not in the supported subset",
        )

    def test_additional_properties_must_be_false(self):
        self.check(
            {"type": "object", "properties": {}}, "additionalProperties: must be false"
        )

    def test_type_is_reserved(self):
        self.check(self.schema(type={"type": "string"}), "`type` is reserved")

    def test_x_size(self):
        array = {"type": "array", "items": {"type": "number"}}
        self.check(self.schema(x={**array, "x-size": "nq"}), "x-size must be one of")
        self.check(
            self.schema(x={**array, "x-scalar-broadcast": True}),
            "x-scalar-broadcast must be true, with x-size",
        )

    def test_defaults(self):
        self.check(self.schema(x={"type": "number", "default": "1"}), "invalid default")
        self.check(
            self.schema(x={"type": "string", "enum": ["a"], "default": "b"}),
            "invalid default",
        )
        # JSON has no nan, but Python's json reads NaN.
        for nan in ("nan", float("nan")):
            self.check(
                self.schema(x={"type": "number", "default": nan}), "invalid default"
            )
        required = self.schema(x={"type": "number", "default": 1})
        required["required"] = ["x"]
        self.check(required, "a required key cannot have a default")

    def test_lower_bounds(self):
        number = {"type": "number"}
        self.check(
            self.schema(x={**number, "minimum": 0, "exclusiveMinimum": 0}),
            "minimum and exclusiveMinimum exclude each other",
        )
        self.check(
            self.schema(x={**number, "minimum": "0"}),
            "properties.x: minimum must be a finite number",
        )
        self.check(
            self.schema(x={"type": "string", "minimum": 0}),
            "minimum not allowed here",
        )
        self.check(
            self.schema(x={**number, "exclusiveMinimum": 0, "default": 0}),
            "invalid default",
        )
        array = {"type": "array", "x-size": "nr"}
        self.check(
            self.schema(x={**array, "items": number, "minimum": 0}),
            "minimum not allowed here",
        )
        self.check(
            self.schema(x={**array, "items": {**number, "maximum": 1}}),
            "items must be",
        )
        self.check(
            self.schema(
                x={**array, "items": {**number, "minimum": 0}, "default": [1, -1]}
            ),
            "invalid default",
        )

    def test_families_are_fixed(self):
        self.check(
            self.schema(),
            "unknown family 'friction' (families: dynamics, integrator, ",
            family="friction",
        )

    def test_x_cpp_type(self):
        self.check(
            self.schema(x={"type": "array", "x-cpp-type": "Eigen::Vector3d"}),
            "unsupported x-cpp-type",
        )

    def test_x_family(self):
        self.check(
            self.schema(x={"x-family": "friction"}), "no type of family 'friction'"
        )

    def test_ref(self):
        self.check(self.schema(x={"$ref": "missing.schema.json"}), "is not one of the")

    def test_command_line_reports_errors(self):
        path = self.dir / "bad.schema.json"
        path.write_text("{")
        result = subprocess.run(
            [
                sys.executable,
                GENERATOR,
                "--target",
                "t",
                "--output-dir",
                self.dir,
                "--schema",
                f"residual={path}",
            ],
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn(f"error: {path}", result.stderr)


if __name__ == "__main__":
    unittest.main()
