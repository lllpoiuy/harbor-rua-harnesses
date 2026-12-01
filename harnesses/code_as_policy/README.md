# Code-as-Policies (CaP) Harness

HexaShell-style Code-as-Policies harness executing Python cells inside a persistent in-container Python cell kernel with direct access to `harbor_rua.client.Robot`.

- Automatically receives `{robot_api_md}` (devices, cameras, workspace bounds, SDK signature) and opt-in `{environment_prompt}` from the active simulator adapter.
- Works identically on single-arm (LIBERO, MockArm) and dual-arm (RoboDojo, RoboLab) embodiments.
- **Zero extra kernel dependencies required**: `harbor-rua` runs a built-in pure-stdlib Unix-socket persistent Python worker with no Jupyter dependency.
- Declares `runtime.check_imports: [numpy, PIL]` and `runtime.python_packages: [numpy, pillow]` so `robot-1` verifies (and auto-installs from stable China PyPI mirrors if missing) common math/image libraries before Turn 0.
