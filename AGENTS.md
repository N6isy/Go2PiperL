# Repository Guidelines

## Repository organization

- This repository is a lightweight collaboration repository divided by top-level directories. It is **not** a single application, a single Python package, or a Python monorepo that needs a shared package registry.
- Keep the four modules independent:
  - `vision/`: front-view trash detection and segmentation. It produces trash detections and masks for navigation.
  - `navigation/`: consumes front-view perception results and produces commands that move the robot dog in front of the target trash.
  - `locomotion/`: Robot Lab / Isaac Lab reinforcement-learning code for low-level robot-dog locomotion.
  - `simulator/`: integration-only Isaac Lab scene and runner for exercising vision, navigation, and locomotion together.
- Each contributor should work inside the module they own. Keep module-specific source code, dependencies, configuration, launch scripts, tests, and documentation inside that module's directory.
- Commands should normally be run after entering the relevant module directory. Do not make a root-level environment or installation step a prerequisite for using an individual module.

## Architecture constraints

- Do **not** turn the repository root into an installable Python package. In particular, do not add a root `setup.py`, a root package-oriented `pyproject.toml`, a namespace package, or a root editable-install target that combines the modules.
- Cross-module imports are allowed and expected when implementing the final closed-loop pipeline. Prefer explicit imports and stable, documented module interfaces so that a main program can call vision, navigation, and locomotion in sequence.
- A root-level or dedicated integration main program is allowed to orchestrate the complete pipeline. It should call the modules through their public interfaces without moving their internal implementations into one shared root package.
- `simulator/` is such an integration consumer, not a shared implementation package. Keep the editable navigation algorithm separate from scene construction, and do not move ownership of vision or locomotion code into it.
- Do **not** add a shared package registry, plugin registry, service container, or module auto-discovery framework unless the pipeline design specifically needs one. A straightforward main program with explicit module calls is preferred.
- Root-level files may include repository-wide documentation, collaboration guidance, licensing, genuinely shared non-packaging configuration, and the final pipeline entry point or integration configuration. A request to modify one module still does not authorize unrelated restructuring of the other modules.
- When adding cross-module integration, follow the agreed data flow and interface design. If those interfaces have not yet been specified and the choice would materially affect multiple module owners, request an architecture decision instead of inventing an incompatible contract.

## Locomotion module

- `locomotion/` is intentionally self-contained. Enter that directory before installing its dependencies or running its scripts.
- The internal Python distribution and import package are still named `robot_lab`. The top-level directory rename to `locomotion` does not authorize renaming that package, rewriting its imports, or registering the entire repository as a replacement package.
- Preserve the existing Robot Lab structure unless a locomotion-specific task requires a focused change.
- Launchers must use the Python interpreter from the caller's current shell environment. Do not hard-code a Conda environment name such as `vla`, an absolute environment path, a username, or a machine-specific workspace path.

## Shell scripts

- Keep user-editable launch settings together in a clearly marked section near the top of each script.
- Assign those settings directly, for example `TASK_NAME="unitree_go2_random_mlp"`. Do not use environment-variable fallback expressions such as `TASK_NAME="${TASK_NAME:-unitree_go2_random_mlp}"`.
- Treat editing the constants and then running the script as the supported configuration workflow. Do not require callers to set environment variables to configure a launcher.
- When one launcher reuses another script, pass settings through explicit command-line arguments instead of exported configuration variables.
- Environment variables required by a child process are allowed internally, but their values must come from the script's explicit settings rather than serving as the user-facing configuration interface.
