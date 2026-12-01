# ZAP Harness (`arXiv:2610.35817`)

Paper-faithful 5-tool ZAP harness:
- Tools: `move_to`, `set_gripper`, `change_query`, `update_todo`, `done`.
- Symmetric ZAP angle representation `(slot_yaw_deg, tilt_deg, tilt_dir_deg)` in both observations and actions.
- Works across single-arm (LIBERO, MockArm) and dual-arm (RoboDojo, RoboLab) embodiments via `{embodiment_prompt}` and opt-in `{environment_prompt}`.
