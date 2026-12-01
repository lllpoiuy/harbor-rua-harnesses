# harbor-rua-harnesses

Standalone, paper-faithful **Harbor RUA (`robot-1`)** harness catalog — cleanly decoupled from the core `harbor` and `harbor-rua` repositories and from individual simulator packages (`harbor-rua-libero`, etc.).

## Architecture: 3-Layer Separation

| Layer | Owned By | Complexity | Contents |
| --- | --- | --- | --- |
| **Task** | Benchmark task (`instruction.md`) | O(tasks) | Natural-language goal & per-episode seed |
| **Environment / Embodiment** | Simulator adapter (`EmbodimentSpec`) | O(benchmarks) | Devices, cameras, workspace bounds, calibration, and optional pure physical `metadata["environment_prompt"]` |
| **Harness** | **This repository** | O(methods) | Model-facing tool surface / JSON protocol, observation encoding, orientation representation, history policy, and paper prompt |

Because each harness dynamically adapts to `obs.devices`, `spec.arm_names()`, `$arm_names`, `{embodiment_prompt}`, `{robot_api_md}`, and opt-in `{environment_prompt}`, a single harness works across **both single-arm (LIBERO, MockArm) and dual-arm (RoboDojo, RoboLab)** embodiments without per-task branching.

## Available Harnesses

| Harness | Path | Paper / Style | Response Mode | Single-Arm | Dual-Arm | Extra Container Deps |
| --- | --- | --- | --- | :---: | :---: | --- |
| **PEAR** | `harnesses/pear/harness.yaml` | `mit-han-lab/pear` (delta cm/rad JSON) | `json_block` | Yes | Yes | None |
| **Code-as-Policies** | `harnesses/code_as_policy/harness.yaml` | HexaShell-style Python cells | `tool_calls` | Yes | Yes | `harbor-rua[jupyter]` |
| **ZAP** | `harnesses/zap/harness.yaml` | arXiv:2610.35817 (5-tool ZAP deg) | `tool_calls` | Yes | Yes | None |
| **RoboProbe / JustRUA** | `harnesses/roboprobe_justrua/harness.yaml` | RoboProbe L3 + JustRUA (20-step EEF) | `tool_calls` | Yes | Yes | `harbor-rua[jupyter]` |
| **JustRUA (Flat Dual-Arm)** | `harnesses/roboprobe_justrua/dual_arm_flat.yaml` | Paper-exact `left_*` / `right_*` schema | `tool_calls` | No (`min_arms: 2`) | Yes | `harbor-rua[jupyter]` |
| **Direct EEF** | `harnesses/direct_eef/harness.yaml` | Open-RUA pose + B-spline + gripper | `tool_calls` | Yes | Yes | None |
| **Stitched Multi-View** | `harnesses/stitched_multiview/harness.yaml` | User visual & context hooks | `tool_calls` | Yes | Yes | None |

> Optional paper-exact benchmark presets live under `harnesses/pear/presets/` (`libero.yaml`, `robodojo.yaml`) for reproducing paper-specific examples or running against older simulator images that do not yet populate `EmbodimentSpec.metadata["environment_prompt"]`.

## Usage with Harbor (`robot-1`)

### Local CLI
```bash
harbor run --agent robot-1 --model openai/gpt-5.4 \
  --ak harness=/path/to/harbor-rua-harnesses/harnesses/pear/harness.yaml \
  --ak task=libero_spatial/0 --ak seed=0
```

### Remote Harbor Server / TI-ONE (inline dict)
Load any `harness.yaml` via `yaml.safe_load` and pass it directly as `agent.kwargs.harness` in your Harbor Job config — zero Harbor redeployment required.

## Testing

```bash
pytest tests/ -v
```
