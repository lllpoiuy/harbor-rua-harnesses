# RoboProbe (`L3_Inspect_EEF`) + JustRUA Harnesses

- **`harness.yaml`** — Embodiment-agnostic single/multi-arm variant (`arms: {<arm_name>: {x, y, z, roll, pitch, yaw, gripper}}`), works on LIBERO (`arm`), RoboDojo (`left_arm`/`right_arm`), and MockArm.
- **`dual_arm_flat.yaml`** — Paper-exact flat dual-arm variant (`left_*` / `right_*` top-level arguments, `min_arms: 2`), dynamically resolving `left`/`right` or `left_arm`/`right_arm` device names.

Both variants use flat-line RPY-deg observations, 20-step motion truncation, and a persistent in-container Python scratchpad (zero-dependency stdlib persistent kernel fallback, or Jupyter when `harbor-rua[jupyter]` is installed).
