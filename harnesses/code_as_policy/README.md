# Code-as-Policies (CaP) Harness

HexaShell-style Code-as-Policies harness executing Python cells inside a persistent in-container Python cell kernel with direct access to `harbor_rua.client.Robot`.

- Automatically receives `{robot_api_md}` (devices, cameras, workspace bounds, SDK signature) and opt-in `{environment_prompt}` from the active simulator adapter.
- Works identically on single-arm (LIBERO, MockArm) and dual-arm (RoboDojo, RoboLab) embodiments.
- **Zero extra kernel dependencies required**: `harbor-rua` automatically falls back to its pure-stdlib Unix-socket persistent Python worker when `harbor-rua[jupyter]` is not installed in the simulator container.
- Declares `runtime.check_imports: [numpy, PIL]` and `runtime.python_packages: [numpy, pillow]` so `robot-1` verifies (and auto-installs if missing) common math/image libraries before Turn 0.
