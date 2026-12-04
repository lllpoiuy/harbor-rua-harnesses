from pathlib import Path

import pytest

from harbor_rua.harness import load_harness


@pytest.fixture
def harness():
    root = Path(__file__).resolve().parents[1]
    return load_harness(root / "harnesses/trajectory_act/harness.yaml")


def call(call_id, name, arguments):
    return {"id": call_id, "type": "function",
            "function": {"name": name, "arguments": arguments}}


def test_repeated_validation_failures_reuse_current_observation(harness):
    initial = [{"type": "text", "text": "### Goal\nTask\n\n"}]
    current = [{"type": "text", "text": "Head camera: "},
               {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64,AQ=="}},
               {"type": "text", "text": "\nState: {}"}]
    messages = [
        {"role": "user", "content": initial},
        {"role": "assistant", "tool_calls": [call("move", "act", "{}")]},
        {"role": "tool", "tool_call_id": "move", "content": ""},
        {"role": "user", "content": current},
    ]
    for cid, name, args, reason in [
        ("a", "act", "{", "Tool arguments are not valid JSON"),
        ("b", "finished", "null", "finished requires an empty argument object"),
    ]:
        tc = call(cid, name, args)
        inv, = harness.parse_response("", [tc], None)
        assert inv.directive.resolved_actions() == []
        result = inv.directive.handler(inv.arguments, None, None, {}, {})
        messages.extend([{"role": "assistant", "tool_calls": [tc]},
                         {"role": "tool", "tool_call_id": cid, "content": result}])
        assert harness.prepare_messages(messages)[-1] == {
            "role": "tool", "tool_call_id": cid,
            "content": [{"type": "text", "text": "Action rejected; neither arm moved. Error: " + reason}, *current],
        }


@pytest.mark.parametrize("calls", [[], [call("a", "act", "{}"), call("b", "finished", "{}")],
                                  [call("a", "move_eef", "{}")]])
def test_protocol_failure_terminates(harness, calls):
    with pytest.raises(RuntimeError) as exc:
        harness.parse_response("", calls, None)
    assert type(exc.value).__name__ == "CapabilityFailure"
