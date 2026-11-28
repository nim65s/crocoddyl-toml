# crocoddyl-toml

Describe [crocoddyl](https://github.com/loco-3d/crocoddyl) optimal control
problems in TOML files, and build them in C++.

**Status: work in progress.** Files are parsed and validated
(`crocoddyl_toml::load_file`), and crocoddyl models are built from them
(`build_model`, `build_problem`).

```cpp
#include <crocoddyl-toml/build.hpp>
#include <crocoddyl-toml/document.hpp>

const crocoddyl_toml::Document document = crocoddyl_toml::load_file("goal.toml");
const crocoddyl_toml::BuildContext context{state, nullptr, nullptr};
// A new model on every call: one per node.
auto running = crocoddyl_toml::build_model(document, "running", context, 0.01);
// Or the whole horizon of the file's [problem] table.
auto problem = crocoddyl_toml::build_problem(document, context, x0);
```

Each type (a residual, an activation, ...) is defined once, by a JSON Schema
file in `schemas/`. At build time, `cmake/crocoddyl_toml_generate.py` turns
the schema files into C++ structs and strict parsers, and writes
`crocoddyl-toml.schema.json`, the JSON Schema of a whole file. Installed in
`share/crocoddyl-toml/`, it lets editors check a file as it is typed: start
the file with `#:schema <path to crocoddyl-toml.schema.json>` (taplo, Even
Better TOML).

Each type also has a build function, written by hand, that turns its struct
into a crocoddyl model. Its signature depends on the family (see
`include/crocoddyl-toml/build.hpp`):

```cpp
std::shared_ptr<Model> build(const <Type><Family>Spec& spec,
                             const <Family>Args& args, const Where& where);
```

| Family | `Model` (crocoddyl) | `<Family>Args` |
|---|---|---|
| dynamics | `DifferentialActionModelAbstract` | context, actuation, costs, constraints (or nullptr) |
| integrator | `ActionModelAbstract` | dynamics (the differential model), dt |
| actuation | `ActuationModelAbstract` | context |
| residual | `ResidualModelAbstract` | context, nu |
| activation | `ActivationModelAbstract` | nr, residual (its type, for messages) |
| constraint | `ConstraintModelAbstract` | context, nu |

`where` names the table in errors (`BuildError` with file:line:col and key
path), checks robot-dependent sizes (`where.sized`) and finds frames
(`frame_id`).

## Build

With [nix](https://nixos.org/):

```bash
nix build -L                # Release build, runs the tests
nix develop -c bash -c 'cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug && cmake --build build -j && ctest --test-dir build'
```

Without nix, you need CMake 3.22, a C++17 compiler,
[jrl-cmakemodules](https://github.com/jrl-umi3218/jrl-cmakemodules),
crocoddyl 3.2.0, pinocchio 4.1.0, Eigen 3.4, toml++ 3.4.0, and doctest and
example-robot-data for the tests. The package is plain CMake, so colcon builds it too.

## Acknowledgment

crocoddyl-toml starts from **crocoddyl_yaml** (PAL Robotics, `control/crocoddyl_yaml`,
written by PepMS between 2024-12-16 and 2024-12-20). That library showed that a
crocoddyl OCP can be described in a data file and built by one factory per
model family. crocoddyl-toml keeps that architecture and its idea of reusable
stages, and re-implements the rest: TOML instead of YAML, schema files
compiled into typed C++ code, the crocoddyl 3 and pinocchio 4 APIs, and types
added by other libraries through the same schema files.

## License

BSD-3-Clause, see [LICENSE](LICENSE).
