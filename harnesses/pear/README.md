# PEAR Harness (`mit-han-lab/pear`)

Paper-faithful implementation of **PEAR** (*Post-training Engine for Agentic Robotics*) on top of `harbor-rua`:

- **Protocol**: Free-form reasoning + single fenced `json` block (`response_mode: json_block`, no OpenAI tool calling).
- **Isomorphic Observation/Action JSON**: Automatically adapts to any number of arms declared in `EmbodimentSpec`:
  - Single-arm (`arm`, e.g. LIBERO): `{"arm": {"x","y","z","roll","pitch","yaw"}, "gripper": {"width"}}`
  - Dual-arm (`left_arm`, `right_arm`, e.g. RoboDojo / RoboLab): `{"left_arm": ..., "right_arm": ..., "left_gripper": {"width"}, "right_gripper": {"width"}}`
- **Units**: Delta centimeters (`x, y, z`) and delta radians (`roll, pitch, yaw`); signed gripper `width` (`>0` open, `<0` close, `0` hold).
- **Environment facts**: Uses opt-in `{environment_prompt}` from the adapter's `EmbodimentSpec.metadata["environment_prompt"]` so camera and coordinate facts stay with the simulator adapter rather than hardcoded in the harness.

## Optional Paper-Exact Presets

- `presets/libero.yaml`: Standalone LIBERO preset (includes unmirrored vertical-flip LIBERO camera axes directly in the prompt for simulator images that do not yet emit `environment_prompt`).
- `presets/robodojo.yaml`: Paper-exact RoboDojo dual-arm preset (adds the paper's 4-part JSON example and home-return ending rule from `mit-han-lab/pear/pear/envs/robodojo/environment_prompt.md`).
