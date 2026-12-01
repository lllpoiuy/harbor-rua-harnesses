# Code-as-Policies (CaP) Harness

HexaShell-style Code-as-Policies harness executing Python cells inside a persistent
Jupyter kernel (`harbor-rua[jupyter]`) with direct access to `harbor_rua.client.Robot`.

- Automatically receives `{robot_api_md}` (devices, cameras, workspace bounds, SDK signature) and opt-in `{environment_prompt}` from the active simulator adapter.
- Works identically on single-arm (LIBERO, MockArm) and dual-arm (RoboDojo, RoboLab) embodiments.
- Requires `harbor-rua[jupyter]` installed in the target simulator container.
