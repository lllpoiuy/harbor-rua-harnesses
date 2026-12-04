"""Harbor RUA compiler for the recorded absolute grasp-center trajectory policy."""
from copy import deepcopy
from io import BytesIO
import json
from pathlib import Path
from uuid import uuid4
import warnings

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation
from harbor_rua.contracts.actions import parse_robot_action
from harbor_rua.guards.compat import HarnessRequirements
from harbor_rua.harness.protocol import (
    CompiledDirective, FormattedObservation, ImagePart, ParsedInvocation, TextPart,
)
from harbor_rua.harness.spec import ModelSamplingConfig


class InvalidTargets(ValueError):
    """A recoverable refusal before a robot action exists."""


class CapabilityFailure(RuntimeError):
    """The model violated the trajectory_act single-call protocol."""


class TrajectoryAct:
    name = "trajectory_act"
    response_mode = "tool_calls"
    max_image_turns = None
    sampling = ModelSamplingConfig(parallel_tool_calls=False, preserve_reasoning_in_history=True)

    def __init__(self, config=None):
        self.config = config
        root = Path(__file__).parent
        self.system = (root / "system.txt").read_text()
        self.tools = json.loads((root / "tools.json").read_text())
        self.observation = None

    def requirements(self):
        return HarnessRequirements(required_actions=frozenset({"pose", "control"}),
                                   min_arms=2, max_arms=2, requires_cameras=True)

    def render_system_prompt(self, spec, *, instruction=""):
        return self.system

    def tool_schemas(self, spec):
        return deepcopy(self.tools)

    def format_observation(self, obs, spec, *, camera_images=None, receipt=None,
                           local_state=None, instruction=None, turn_index=0):
        self.observation = obs
        parts = []
        if turn_index == 0:
            parts.append(TextPart(f"### Goal\n{obs.instruction or instruction}\n\n"))
        for camera, label in (("head", "Head"), ("left_wrist", "Left wrist"),
                              ("right_wrist", "Right wrist")):
            data = (camera_images or {}).get(camera)
            if data is None:
                data = Path(obs.cameras[camera].image_path).read_bytes()
            if not data.startswith(b"\xff\xd8"):
                buffer = BytesIO()
                with Image.open(BytesIO(data)) as im:
                    im.convert("RGB").save(buffer, format="JPEG", quality=95)
                data = buffer.getvalue()
            parts.extend([TextPart(label + " camera: "),
                          ImagePart(data=data, camera_name=camera, mime_type="image/jpeg")])
        states = []
        for arm in ("left", "right"):
            feedback = obs.devices[arm + "_arm"]
            pose = feedback.grasp_site_pose
            q = np.array(pose.quaternion)
            with warnings.catch_warnings():
                warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
                angles = Rotation.from_quat(q[[1, 2, 3, 0]]).as_euler("xyz") / np.pi
            angles = np.round((np.round(angles, 3) + 1.) % 2. - 1., 3)
            angles[angles == 0.] = 0.
            values = ",".join(f"{x:.3f}" for x in (*pose.position, *angles))
            states.append(f'"{arm}":{{"ee_pose":[{values}],"gripper":{feedback.gripper_measured:.3f}}}')
        parts.append(TextPart("\nState: {" + ",".join(states) + "}"))
        return FormattedObservation(parts)

    def compile_call(self, tool_name, arguments, spec, *, state_version=None):
        schema = next((t["function"] for t in self.tools if t["function"]["name"] == tool_name), None)
        if schema is None:
            raise ValueError(f"Unknown tool {tool_name!r}")
        if tool_name == "finished" and arguments != {}:
            raise InvalidTargets("finished requires an empty argument object")
        if tool_name == "act":
            if not isinstance(arguments, dict) or not arguments or arguments.keys() - {"left", "right"}:
                raise InvalidTargets("act requires left and/or right arm targets")
            for target in arguments.values():
                if not isinstance(target, dict) or not target or target.keys() - {"position", "orientation", "gripper"}:
                    raise InvalidTargets("Arm targets use position, orientation and/or gripper")
                for key, value in target.items():
                    values = [value] if key == "gripper" else value
                    if not isinstance(values, list) or (key != "gripper" and len(values) != 3):
                        raise InvalidTargets("Pose components must contain three numbers")
                    if any(type(v) not in (float, int) or not np.isfinite(v) for v in values):
                        raise InvalidTargets("Targets must be finite numbers")
                    if key == "gripper" and not 0 <= value <= 1:
                        raise InvalidTargets("gripper must be between 0 and 1")
        action = {"request_id": uuid4().hex}
        if tool_name == "finished":
            action.update(kind="control", op="finish")
        else:
            if self.observation is None or state_version != self.observation.state_version:
                raise ValueError("Missing action-start observation for this state version")
            arms = {}
            for side, target in arguments.items():
                arm = side + "_arm"
                mapped = {}
                if "position" in target or "orientation" in target:
                    current = self.observation.devices[arm].grasp_site_pose
                    quaternion = current.quaternion
                    if "orientation" in target:
                        r = Rotation.from_euler("xyz", np.asarray(target["orientation"]) * np.pi)
                        quaternion = r.as_quat()[[3, 0, 1, 2]].tolist()
                    mapped["pose"] = {"position": target.get("position", current.position),
                                      "quaternion": quaternion}
                if "gripper" in target:
                    mapped["gripper"] = target["gripper"]
                arms[arm] = mapped
            action.update(kind="pose", arms=arms, expected_state_version=state_version)
        return CompiledDirective(kind="robot_action", action=parse_robot_action(action))

    def parse_response(self, assistant_text, tool_calls, spec, *, state_version=None):
        if len(tool_calls) != 1:
            raise CapabilityFailure("Expected exactly one act or finished tool call")
        call = tool_calls[0]
        function = call["function"]
        name = function["name"]
        args = function["arguments"]
        try:
            if isinstance(args, str):
                try:
                    args = json.loads(args)
                except ValueError:
                    raise InvalidTargets("Tool arguments are not valid JSON") from None
            if name not in ("act", "finished"):
                raise CapabilityFailure("Expected act targets or finished() without arguments")
            directive = self.compile_call(name, args, spec, state_version=state_version)
        except InvalidTargets as exc:
            text = f"Action rejected; neither arm moved. Error: {exc}"
            directive = CompiledDirective(kind="custom_handler", handler=lambda *_: text)
        return [ParsedInvocation(call["id"], name, args if isinstance(args, dict) else {}, directive)]

    def format_tool_result(self, invocation, receipts):
        for receipt in receipts:
            if not receipt.accepted:
                return f"Action rejected; neither arm moved. Error: {receipt.stop_reason}"
        return ""

    def prepare_messages(self, messages):
        merged = []
        observation = []
        for index, message in enumerate(messages):
            if message["role"] == "user":
                observation = [part for part in message["content"]
                               if not part.get("text", "").startswith("### Goal\n")]
            if (message["role"] == "tool" and isinstance(message["content"], str)
                    and message["content"].startswith("Action rejected; neither arm moved. Error:")
                    and (index + 1 == len(messages) or messages[index + 1]["role"] != "user")):
                # Argument rejection produces no new sim frame. Reuse the same decision observation.
                message = {**message, "content": [{"type": "text", "text": message["content"]}, *observation]}
            if message["role"] == "assistant" and "_native_record" in message:
                history = []
                for item in message["_native_record"]:
                    if item["type"] == "reasoning":
                        history.append({k: v for k, v in item.items() if k != "status"})
                    elif item["type"] == "function_call":
                        history.append({k: item[k] for k in ("type", "call_id", "name", "arguments")})
                    else:
                        history.append(item)
                message = {**message, "_native_record": history}
            if message["role"] == "user" and merged and merged[-1]["role"] == "tool":
                previous = merged.pop()
                error = previous["content"]
                prefix = [{"type": "text", "text": error}] if error else []
                merged.append({**previous, "content": prefix + message["content"]})
            else:
                merged.append(message)
        return merged
