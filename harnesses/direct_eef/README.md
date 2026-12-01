# Direct EEF Harness (Open-RUA Style)

Clean general-purpose tool-calling harness providing `move_pose`, `move_trajectory`
(waypoints / clamped B-spline), `set_gripper`, and `finish`. Uses `$arm_names`,
`{embodiment_prompt}`, and opt-in `{environment_prompt}` so it runs unmodified across
single-arm and multi-arm embodiments.
