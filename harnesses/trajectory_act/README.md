# Trajectory-Act Harness (RoboDojo Dual-Arm)

Full-history dual-arm RoboDojo `trajectory_act` harness ported from `agent-rollout`:

- **Tools**: `act(left?, right?)` (absolute world-frame grasp-center `position` in meters, extrinsic XYZ `orientation` divided by $\pi$, normalized `gripper` in `[0, 1]`) and `finished()`.
- **Observation**: Turn-0 `### Goal` header + ordered 3-camera images (`Head camera: `, `Left wrist camera: `, `Right wrist camera: `; JPEG encoded when Pillow is installed, PNG fallback otherwise) + compact 3-decimal `State` JSON.
- **History**: Keeps all observation images across the episode (no pruning).
- **Partial Updates & Error Recovery**: Omitted `position`/`orientation` holds the action-start TCP value; omitted `gripper` retains the previous gripper command. Invalid JSON, bad targets, multi-tool calls, or unknown tool names raise `ValueError` so `robot-1` feeds back the rejection reason and retries within `sampling.max_consecutive_format_errors` (configured to `20`).
