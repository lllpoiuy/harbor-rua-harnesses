# trajectory_act

Pass `harnesses/trajectory_act/harness.yaml` to robot-1 with container execution, the Responses API, full history (`use_previous_response_id=false`), and a budget of 100 calls. Select the endpoint, model and reasoning effort in the job. The container needs NumPy, Pillow and SciPy.

The initial goal comes from the reset observation, which can contain layout-specific instructions. Each turn shows the head, left wrist and right wrist RGB views, followed by both measured grasp-center poses and gripper openings. The tool interface is defined in `tools.json` and the original system prompt is in `system.txt`.

The environment must report world-frame grasp-center poses, accept simultaneous absolute targets for both arms, retain omitted gripper commands, and reject an unplannable motion before either arm moves. It owns the flange transform and native planner. Retrying after a rejected action uses the new tool response with the original call ID. For historical image-identical comparisons, supply the archived JPEGs at the observation boundary; live rendering can vary between resets.
