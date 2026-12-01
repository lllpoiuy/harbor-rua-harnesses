# Stitched Multi-View Harness

Demonstrates zero-package-change visual and context hooks:
- `observation.image_transform`: horizontally stitches all camera views into a single PNG (`stitch_transform.py:stitch_cameras_horizontal`).
- `context.messages_transform`: keeps Turn 0 and the latest frame (`stitch_transform.py:keep_first_and_latest_image`).
