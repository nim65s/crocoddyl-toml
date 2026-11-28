# crocoddyl-toml built from this checkout. It is a copy of pkgs/crocoddyl-toml.nix
# of gepetto/nix, with `src` replaced by the local file set. Once that file is
# merged upstream, flake.nix switches to a plain `overrideAttrs.crocoddyl-toml`.
{
  lib,
  stdenv,
  cmake,
  pkg-config,
  crocoddyl,
  doctest,
  eigen,
  example-robot-data,
  jrl-cmakemodules,
  pinocchio,
  python3,
  taplo,
  tomlplusplus,
}:

stdenv.mkDerivation (finalAttrs: {
  pname = "crocoddyl-toml";
  version = "0.0.0";

  src = lib.fileset.toSource {
    root = ./..;
    fileset = lib.fileset.unions [
      ../CMakeLists.txt
      ../cmake
      ../include
      ../package.xml
      ../python
      ../schemas
      ../src
      ../tests
    ];
  };

  nativeBuildInputs = [
    cmake
    pkg-config
    python3
  ];

  buildInputs = [ jrl-cmakemodules ];

  propagatedBuildInputs = [
    crocoddyl
    eigen
    pinocchio
    tomlplusplus
  ];

  checkInputs = [
    doctest
    example-robot-data
  ];

  # Checks the test files against the generated editor schema.
  nativeCheckInputs = [ taplo ];

  cmakeFlags = [
    (lib.cmakeBool "BUILD_PYTHON_INTERFACE" false)
    (lib.cmakeBool "BUILD_TESTING" finalAttrs.finalPackage.doCheck)
  ];

  doCheck = true;

  strictDeps = true;
  __structuredAttrs = true;

  meta = {
    description = "Optimal control problem descriptions in TOML for crocoddyl";
    homepage = "https://github.com/loco-3d/crocoddyl-toml";
    license = lib.licenses.bsd3;
    maintainers = [ ];
    platforms = lib.platforms.unix;
  };
})
