"""Cross-embodiment validation matrix for all standalone harbor-rua harnesses.

Verifies every harness loads cleanly and compiles valid, guard-checked RobotActions
across single-arm (MockArm / LIBERO-like) and dual-arm (RoboDojo-like) embodiments.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from harbor_rua.codecs.orientation import rpy_to_quat
from harbor_rua.contracts import (
    ArmFeedback,
    CameraObservation,
    CameraSpec,
    ControlCapabilities,
    DeviceSpec,
    EmbodimentSpec,
    PoseAction,
    PoseSE3,
    ResetParams,
    RobotObservation,
    TrajectoryAction,
)
from harbor_rua.guards import (
    CompatibilityError,
    check_compatibility,
    validate_robot_action,
)
from harbor_rua.harness import (
    DeclarativeHarnessCompiler,
    FormattedObservation,
    TextPart,
    load_harness,
    resolve_harness_dict,
)
from harbor_rua.server.adapters import MockArmAdapter

REPO_ROOT = Path(__file__).resolve().parents[1]
HARNESSES_DIR = REPO_ROOT / "harnesses"
MIXINS_DIR = REPO_ROOT / "mixins"


def _make_robodojo_dual_arm_spec_and_obs() -> tuple[EmbodimentSpec, RobotObservation]:
    """Synthetic dual-arm RoboDojo-like embodiment (left_arm + right_arm)."""
    spec = EmbodimentSpec(
        integration="robodojo",
        embodiment_id="robodojo_bimanual_aloha",
        world_frame="world",
        control_frequency_hz=20.0,
        max_episode_steps=400,
        is_simulated=True,
        devices=[
            DeviceSpec(
                name="left_arm",
                kind="arm",
                control_frame="world",
                grasp_site="left_grip_site",
                workspace_min_m=(-0.5, -0.5, 0.0),
                workspace_max_m=(0.6, 0.5, 1.2),
            ),
            DeviceSpec(
                name="right_arm",
                kind="arm",
                control_frame="world",
                grasp_site="right_grip_site",
                workspace_min_m=(-0.5, -0.5, 0.0),
                workspace_max_m=(0.6, 0.5, 1.2),
            ),
        ],
        cameras=[
            CameraSpec(name="head", role="overhead", width=512, height=512),
            CameraSpec(name="left_wrist", role="wrist", width=512, height=512),
            CameraSpec(name="right_wrist", role="wrist", width=512, height=512),
        ],
        capabilities=ControlCapabilities(
            supported_actions=["pose", "trajectory", "device", "control"],
            supported_clock_modes=["paused", "realtime"],
            pose_solver="native_ik",
            rotation_dof="full",
            gripper_mode="continuous",
        ),
        metadata={
            "gripper_max_width_m": 0.10,
            "environment_prompt": "- head: fixed overhead camera; +x up, +y left.",
        },
    )
    start_q = rpy_to_quat(-1.57, 0.0, 1.57)
    obs = RobotObservation(
        observation_id="obs_dojo_0",
        state_version=0,
        native_steps=0,
        remaining_steps=400,
        ended=False,
        instruction="Pass the cup from the right hand to the left hand.",
        observation_profile="rgb_calibrated",
        devices={
            "left_arm": ArmFeedback(
                grasp_site_pose=PoseSE3(
                    position=(0.25, 0.22, 0.30), quaternion=start_q
                ),
                gripper_measured=1.0,
                gripper_command=1.0,
                metadata={
                    "base_frame_pose": {
                        "x_m": 0.25,
                        "y_m": 0.22,
                        "z_m": 0.30,
                        "roll_rad": -1.57,
                        "pitch_rad": 0.0,
                        "yaw_rad": 1.57,
                    },
                    "gripper_gap_m": 0.10,
                },
            ),
            "right_arm": ArmFeedback(
                grasp_site_pose=PoseSE3(
                    position=(0.25, -0.22, 0.30), quaternion=start_q
                ),
                gripper_measured=0.5,
                gripper_command=0.5,
                metadata={
                    "base_frame_pose": {
                        "x_m": 0.25,
                        "y_m": -0.22,
                        "z_m": 0.30,
                        "roll_rad": -1.57,
                        "pitch_rad": 0.0,
                        "yaw_rad": 1.57,
                    },
                    "gripper_gap_m": 0.05,
                },
            ),
        },
        cameras={
            "head": CameraObservation(
                name="head",
                image_path="/tmp/head.png",
                width=512,
                height=512,
                captured_at_s=0.0,
            ),
            "left_wrist": CameraObservation(
                name="left_wrist",
                image_path="/tmp/left_wrist.png",
                width=512,
                height=512,
                captured_at_s=0.0,
            ),
            "right_wrist": CameraObservation(
                name="right_wrist",
                image_path="/tmp/right_wrist.png",
                width=512,
                height=512,
                captured_at_s=0.0,
            ),
        },
    )
    return spec, obs


def test_pear_universal_handles_both_libero_single_arm_and_robodojo_dual_arm(
    tmp_path: Path,
) -> None:
    pear = load_harness(HARNESSES_DIR / "pear" / "harness.yaml")
    assert isinstance(pear, DeclarativeHarnessCompiler)
    assert pear.response_mode == "json_block"

    # 1. Single-arm (MockArm / LIBERO-like)
    adapter = MockArmAdapter()
    single_obs = adapter.reset(
        ResetParams(task="mock/pick-and-place", seed=0, record_video=False),
        output_dir=tmp_path,
    )
    single_spec = adapter.spec().model_copy(
        update={
            "metadata": {
                "gripper_max_width_m": 0.08,
                "environment_prompt": "- agentview: +x down, +y right.",
            }
        }
    )
    check_compatibility(pear.requirements(), single_spec)
    sys_prompt = pear.render_system_prompt(single_spec)
    assert "- agentview: +x down, +y right." in sys_prompt

    fmt_single = pear.format_observation(single_obs, single_spec)
    assert isinstance(fmt_single, FormattedObservation)
    assert isinstance(fmt_single.parts[0], TextPart)
    single_json = json.loads(fmt_single.parts[0].text)
    assert set(single_json.keys()) == {"arm", "gripper"}

    invs_single = pear.parse_response(
        '```json\n{"arm": {"x": 5, "y": -2, "z": 0, "roll": 0, "pitch": 0, "yaw": 0.1}, "gripper": {"width": -1}}\n```',
        [],
        single_spec,
        state_version=0,
    )
    assert len(invs_single) == 1
    act_single = invs_single[0].directive.action
    assert isinstance(act_single, PoseAction)
    assert set(act_single.arms.keys()) == {"arm"}
    assert act_single.arms["arm"].gripper == 0.0
    assert validate_robot_action(act_single, single_spec) is None

    # 2. Dual-arm (RoboDojo-like)
    dojo_spec, dojo_obs = _make_robodojo_dual_arm_spec_and_obs()
    check_compatibility(pear.requirements(), dojo_spec)
    assert "- head: fixed overhead camera" in pear.render_system_prompt(dojo_spec)

    fmt_dojo = pear.format_observation(dojo_obs, dojo_spec)
    assert isinstance(fmt_dojo, FormattedObservation)
    assert isinstance(fmt_dojo.parts[0], TextPart)
    dojo_json = json.loads(fmt_dojo.parts[0].text)
    assert set(dojo_json.keys()) == {
        "left_arm",
        "right_arm",
        "left_gripper",
        "right_gripper",
    }
    assert dojo_json["left_gripper"]["width"] == 10.0
    assert dojo_json["right_gripper"]["width"] == 5.0

    invs_dojo = pear.parse_response(
        '```json\n{"left_arm": {"x": 0, "y": 0, "z": 0, "roll": 1.57, "pitch": 0, "yaw": 0}, '
        '"right_arm": {"x": 0, "y": 0, "z": -5, "roll": 0, "pitch": 0, "yaw": 0}, '
        '"left_gripper": {"width": 0}, "right_gripper": {"width": -1}}\n```',
        [],
        dojo_spec,
        state_version=0,
    )
    assert len(invs_dojo) == 1
    act_dojo = invs_dojo[0].directive.action
    assert isinstance(act_dojo, PoseAction)
    assert set(act_dojo.arms.keys()) == {"left_arm", "right_arm"}
    assert act_dojo.arms["left_arm"].gripper is None
    assert act_dojo.arms["right_arm"].gripper == 0.0
    assert act_dojo.arms["right_arm"].pose is not None
    assert act_dojo.arms["right_arm"].pose.position == pytest.approx((0.0, 0.0, -0.05))
    assert validate_robot_action(act_dojo, dojo_spec) is None


def test_pear_presets_load_and_validate() -> None:
    dojo_spec, dojo_obs = _make_robodojo_dual_arm_spec_and_obs()
    single_spec = MockArmAdapter().spec()

    pear_libero = load_harness(HARNESSES_DIR / "pear" / "presets" / "libero.yaml")
    check_compatibility(pear_libero.requirements(), single_spec)
    assert "+y toward its right" in pear_libero.render_system_prompt(single_spec)

    pear_dojo = load_harness(HARNESSES_DIR / "pear" / "presets" / "robodojo.yaml")
    with pytest.raises(CompatibilityError):
        check_compatibility(pear_dojo.requirements(), single_spec)
    check_compatibility(pear_dojo.requirements(), dojo_spec)
    fmt = pear_dojo.format_observation(dojo_obs, dojo_spec)
    assert isinstance(fmt, FormattedObservation)
    assert isinstance(fmt.parts[0], TextPart)
    assert set(json.loads(fmt.parts[0].text).keys()) == {
        "left_arm",
        "right_arm",
        "left_gripper",
        "right_gripper",
    }


def test_all_other_harnesses_work_on_single_and_dual_arm(tmp_path: Path) -> None:
    adapter = MockArmAdapter()
    single_obs = adapter.reset(
        ResetParams(task="mock/pick-and-place", seed=1, record_video=False),
        output_dir=tmp_path,
    )
    single_spec = adapter.spec()
    dojo_spec, dojo_obs = _make_robodojo_dual_arm_spec_and_obs()

    # Code-as-Policies
    cap = load_harness(HARNESSES_DIR / "code_as_policy" / "harness.yaml")
    for sp in (single_spec, dojo_spec):
        check_compatibility(cap.requirements(), sp)
        assert "Robot Python API" in cap.render_system_prompt(sp)

    # ZAP (no longer over-requires `device`; injects embodiment prompt)
    zap = load_harness(HARNESSES_DIR / "zap" / "harness.yaml")
    pose_only_spec = single_spec.model_copy(
        update={
            "capabilities": single_spec.capabilities.model_copy(
                update={"supported_actions": ["pose", "control"]}
            )
        }
    )
    check_compatibility(zap.requirements(), pose_only_spec)
    check_compatibility(zap.requirements(), dojo_spec)
    assert "left_arm" in zap.render_system_prompt(dojo_spec)
    zap_move = zap.compile_call(
        "move_to",
        {
            "arms": {
                "left_arm": {
                    "x": 0.2,
                    "y": 0.2,
                    "z": 0.3,
                    "slot_yaw_deg": 0.0,
                    "tilt_deg": 0.0,
                    "tilt_dir_deg": 0.0,
                }
            }
        },
        dojo_spec,
        state_version=0,
    )
    assert isinstance(zap_move.action, PoseAction)
    assert validate_robot_action(zap_move.action, dojo_spec) is None

    # RoboProbe / JustRUA universal (works on BOTH single-arm `arm` and dual-arm `left_arm`/`right_arm`)
    jr = load_harness(HARNESSES_DIR / "roboprobe_justrua" / "harness.yaml")
    check_compatibility(jr.requirements(), single_spec)
    check_compatibility(jr.requirements(), dojo_spec)
    jr_single = jr.compile_call(
        "move_eef",
        {"arms": {"arm": {"x": 0.2, "y": 0.0, "z": 0.2, "gripper": 0.0}}},
        single_spec,
        state_version=0,
    )
    assert isinstance(jr_single.action, PoseAction)
    assert validate_robot_action(jr_single.action, single_spec) is None

    jr_dual = jr.compile_call(
        "move_eef",
        {
            "arms": {
                "left_arm": {"x": 0.2, "y": 0.2, "z": 0.3},
                "right_arm": {"gripper": 0.0},
            }
        },
        dojo_spec,
        state_version=0,
    )
    assert isinstance(jr_dual.action, PoseAction)
    assert validate_robot_action(jr_dual.action, dojo_spec) is None

    # RoboProbe / JustRUA flat dual-arm variant (rejects single-arm; maps left/right -> left_arm/right_arm)
    jr_flat = load_harness(HARNESSES_DIR / "roboprobe_justrua" / "dual_arm_flat.yaml")
    with pytest.raises(CompatibilityError):
        check_compatibility(jr_flat.requirements(), single_spec)
    check_compatibility(jr_flat.requirements(), dojo_spec)
    jr_flat_act = jr_flat.compile_call(
        "move_eef",
        {
            "left_x": 0.2,
            "left_y": 0.2,
            "left_z": 0.3,
            "right_gripper": 0.0,
        },
        dojo_spec,
        state_version=0,
    )
    assert isinstance(jr_flat_act.action, PoseAction)
    assert set(jr_flat_act.action.arms.keys()) == {"left_arm", "right_arm"}
    assert validate_robot_action(jr_flat_act.action, dojo_spec) is None

    # Direct EEF (valid profiles only, no invalid `fast`)
    direct = load_harness(HARNESSES_DIR / "direct_eef" / "harness.yaml")
    schemas = {
        s["function"]["name"]: s["function"]["parameters"]
        for s in direct.tool_schemas(dojo_spec)
    }
    assert schemas["move_pose"]["properties"]["arm"]["enum"] == [
        "left_arm",
        "right_arm",
    ]
    assert "fast" not in schemas["move_pose"]["properties"]["profile"]["enum"]
    d_traj = direct.compile_call(
        "move_trajectory",
        {
            "arm": "left_arm",
            "points": [[0.2, 0.2, 0.3, 1.0, 0.0, 0.0, 0.0]],
        },
        dojo_spec,
        state_version=0,
    )
    assert isinstance(d_traj.action, TrajectoryAction)
    assert validate_robot_action(d_traj.action, dojo_spec) is None

    # Stitched multi-view
    stitched = load_harness(HARNESSES_DIR / "stitched_multiview" / "harness.yaml")
    check_compatibility(stitched.requirements(), single_spec)
    check_compatibility(stitched.requirements(), dojo_spec)
    fmt_stitched = stitched.format_observation(single_obs, single_spec)
    assert isinstance(fmt_stitched, FormattedObservation)
    stitched_act = stitched.compile_call(
        "move_arm",
        {
            "arm": "right_arm",
            "x": 0.2,
            "y": -0.2,
            "z": 0.3,
            "roll": math.degrees(math.pi),
        },
        dojo_spec,
        state_version=0,
    )
    assert isinstance(stitched_act.action, PoseAction)
    assert validate_robot_action(stitched_act.action, dojo_spec) is None


def test_mixins_composition_and_export_inline_script(tmp_path: Path) -> None:
    import subprocess
    import sys

    single_spec = MockArmAdapter().spec()
    dojo_spec, _ = _make_robodojo_dual_arm_spec_and_obs()

    # 1. Compose direct_eef + python_scratchpad + stitched_multiview mixins
    composed_yaml = tmp_path / "composed.yaml"
    composed_yaml.write_text(
        json.dumps(
            {
                "extends": [
                    str(HARNESSES_DIR / "direct_eef" / "harness.yaml"),
                    str(MIXINS_DIR / "python_scratchpad.yaml"),
                    str(MIXINS_DIR / "stitched_multiview.yaml"),
                ],
                "name": "direct_eef_stitched_python",
                "task_overrides": [
                    {
                        "match": "libero/spatial/*",
                        "system_prompt_append": "Focus on spatial relations carefully.",
                    }
                ],
            }
        ),
        encoding="utf-8",
    )
    composed = load_harness(composed_yaml)
    assert isinstance(composed, DeclarativeHarnessCompiler)
    assert composed.name == "direct_eef_stitched_python"
    tool_names = [t.name for t in composed.config.tools]
    assert "move_pose" in tool_names
    assert "run_python" in tool_names
    assert composed.config.runtime.check_imports == ["numpy", "PIL"]
    assert "PYTHON SCRATCHPAD" in composed.config.system_prompt
    assert "STITCHED MULTI-VIEW" in composed.config.system_prompt
    check_compatibility(composed.requirements(), single_spec)
    check_compatibility(composed.requirements(), dojo_spec)

    # Task override specialization
    specialized = composed.for_task("libero/spatial/0")
    assert "Focus on spatial relations carefully." in specialized.config.system_prompt
    assert composed.for_task("robodojo/cup") is composed

    # 2. Flat inline export script CLI
    out_file = tmp_path / "exported.json"
    proc = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "scripts" / "export_inline_harness.py"),
            str(HARNESSES_DIR / "pear" / "presets" / "libero.yaml"),
            "--output",
            str(out_file),
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    assert proc.returncode == 0
    exported = json.loads(out_file.read_text(encoding="utf-8"))
    assert "extends" not in exported
    assert "system_prompt_append" not in exported
    assert exported["name"] == "pear_delta_libero"
    reloaded = load_harness(exported)
    assert "+y toward its right" in reloaded.render_system_prompt(single_spec)

    # 3. Code-as-Policies declares runtime deps
    cap_flat = resolve_harness_dict(HARNESSES_DIR / "code_as_policy" / "harness.yaml")
    assert cap_flat["runtime"]["check_imports"] == ["numpy", "PIL"]
    assert cap_flat["runtime"]["python_packages"] == ["numpy", "pillow"]

    # 4. Every catalog harness & stitched_multiview mixin exports and bundles cleanly for container execution
    from harbor_rua.harness import (
        bundle_local_hooks,
        find_local_file_hooks,
        has_harness_bundle,
        materialize_harness_bundle,
    )

    for yaml_path in sorted(HARNESSES_DIR.rglob("*.yaml")):
        flat = resolve_harness_dict(yaml_path)
        if find_local_file_hooks(flat):
            bundled = bundle_local_hooks(flat, source_root=yaml_path.parent)
            assert has_harness_bundle(bundled)
            mat, base_dir = materialize_harness_bundle(
                bundled, tmp_path / f"mat_{yaml_path.parent.name}"
            )
            assert load_harness(mat, base_dir=base_dir).name == flat["name"]

    composed_flat = resolve_harness_dict(composed_yaml)
    assert find_local_file_hooks(composed_flat)
    composed_bundled = bundle_local_hooks(composed_flat)
    assert has_harness_bundle(composed_bundled)
    mat_comp, comp_base = materialize_harness_bundle(
        composed_bundled, tmp_path / "mat_composed"
    )
    assert load_harness(mat_comp, base_dir=comp_base).name == "direct_eef_stitched_python"
