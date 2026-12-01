"""User-owned visual & context hooks (zero modifications to harbor-rua required).

Stitches all camera views side-by-side into one composite PNG and retains Turn 0 +
the latest frame in conversation history.
"""

from __future__ import annotations

import copy
import importlib
import io
import struct
import zlib
from typing import Any

from harbor_rua.contracts import EmbodimentSpec, RobotObservation
from harbor_rua.harness import ImagePart, ObservationPart, TextPart


def _decode_simple_rgb_png(png_bytes: bytes) -> tuple[int, int, bytes]:
    """Decode an 8-bit RGB PNG (filter type 0) without external dependencies."""
    if not png_bytes.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError("Expected PNG bytes")
    pos = 8
    width = height = 0
    idat_chunks: list[bytes] = []
    while pos + 8 <= len(png_bytes):
        length, tag = struct.unpack("!I4s", png_bytes[pos : pos + 8])
        pos += 8
        payload = png_bytes[pos : pos + length]
        pos += length + 4  # skip CRC
        if tag == b"IHDR":
            width, height, bit_depth, color_type, _, _, _ = struct.unpack(
                "!IIBBBBB", payload
            )
            if bit_depth != 8 or color_type != 2:
                raise ValueError(
                    f"Pure-Python fallback expects 8-bit RGB PNG (got depth={bit_depth}, type={color_type})"
                )
        elif tag == b"IDAT":
            idat_chunks.append(payload)
        elif tag == b"IEND":
            break
    raw = zlib.decompress(b"".join(idat_chunks))
    stride = width * 3
    rgb = bytearray()
    for y in range(height):
        row_start = y * (stride + 1)
        rgb.extend(raw[row_start + 1 : row_start + 1 + stride])
    return width, height, bytes(rgb)


def _encode_simple_rgb_png(width: int, height: int, rgb: bytes) -> bytes:
    """Encode an 8-bit RGB PNG without external dependencies."""

    def _chunk(tag: bytes, payload: bytes) -> bytes:
        body = tag + payload
        return (
            struct.pack("!I", len(payload))
            + body
            + struct.pack("!I", zlib.crc32(body) & 0xFFFFFFFF)
        )

    stride = width * 3
    raw = bytearray()
    for y in range(height):
        raw.append(0)
        raw.extend(rgb[y * stride : (y + 1) * stride])
    ihdr = struct.pack("!IIBBBBB", width, height, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(raw), level=1)
    return (
        b"\x89PNG\r\n\x1a\n"
        + _chunk(b"IHDR", ihdr)
        + _chunk(b"IDAT", idat)
        + _chunk(b"IEND", b"")
    )


def _hstack_images(images_in_order: list[bytes]) -> tuple[bytes, str]:
    """Horizontally stitch multiple camera images into one composite PNG."""
    try:
        pil_image: Any = importlib.import_module("PIL.Image")
    except ImportError:
        pil_image = None

    if pil_image is not None:
        opened = [pil_image.open(io.BytesIO(b)).convert("RGB") for b in images_in_order]
        total_w = sum(im.width for im in opened)
        max_h = max(im.height for im in opened)
        canvas = pil_image.new("RGB", (total_w, max_h))
        x_off = 0
        for im in opened:
            canvas.paste(im, (x_off, 0))
            x_off += im.width
        out = io.BytesIO()
        canvas.save(out, format="PNG")
        return out.getvalue(), "image/png"

    decoded = [_decode_simple_rgb_png(b) for b in images_in_order]
    total_w = sum(w for w, _, _ in decoded)
    max_h = max(h for _, h, _ in decoded)
    out_rgb = bytearray(total_w * max_h * 3)
    x_off = 0
    for w, h, rgb in decoded:
        src_stride = w * 3
        dst_stride = total_w * 3
        for y in range(h):
            dst_start = y * dst_stride + x_off * 3
            src_start = y * src_stride
            out_rgb[dst_start : dst_start + src_stride] = rgb[
                src_start : src_start + src_stride
            ]
        x_off += w
    return _encode_simple_rgb_png(total_w, max_h, bytes(out_rgb)), "image/png"


def stitch_cameras_horizontal(
    obs: RobotObservation,
    spec: EmbodimentSpec,
    camera_images: dict[str, bytes],
) -> list[ObservationPart]:
    """Combine all available camera views side-by-side into ONE single composite image."""
    del spec
    ordered_names = [name for name in obs.cameras if name in camera_images]
    if not ordered_names:
        return []
    stitched_bytes, mime = _hstack_images([camera_images[n] for n in ordered_names])
    label = f"[Stitched Multi-View (left-to-right): {' | '.join(ordered_names)}]"
    return [
        TextPart(text=label),
        ImagePart(
            data=stitched_bytes,
            mime_type=mime,
            camera_name="_".join(["stitched", *ordered_names]),
        ),
    ]


def keep_first_and_latest_image(
    messages: list[dict[str, Any]],
) -> list[dict[str, Any]]:
    """Custom user history policy: keep Turn 0 initial scene + latest 1 turn's image."""
    img_turn_indices = [
        idx
        for idx, msg in enumerate(messages)
        if msg.get("role") == "user"
        and isinstance(msg.get("content"), list)
        and any(
            isinstance(part, dict) and part.get("type") == "image_url"
            for part in msg["content"]
        )
    ]
    if len(img_turn_indices) <= 2:
        return messages

    keep = {img_turn_indices[0], img_turn_indices[-1]}
    out: list[dict[str, Any]] = []
    for idx, msg in enumerate(messages):
        if idx not in img_turn_indices or idx in keep:
            out.append(msg)
            continue
        cloned = copy.deepcopy(msg)
        parts = cloned.get("content")
        if isinstance(parts, list):
            kept_parts = [
                p
                for p in parts
                if not (isinstance(p, dict) and p.get("type") == "image_url")
            ]
            kept_parts.append(
                {
                    "type": "text",
                    "text": "[Intermediate stitched frame omitted; Turn 0 and latest frame retained.]",
                }
            )
            cloned["content"] = kept_parts
        out.append(cloned)
    return out
