#!/usr/bin/env python3
"""Export any composite RUA harness (+ optional mixins / task override) as a flat inline dict.

The exported JSON/YAML object has all ``extends``, ``system_prompt_append``, and
``remove_tools`` fully resolved, so it can be pasted directly into Harbor Server /
TI-ONE job configs under ``agent.kwargs.harness`` with zero remote filesystem
dependencies.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import yaml

from harbor_rua.harness import DeclarativeHarnessCompiler, resolve_harness_dict


def export_inline_harness(
    harness_path: Path,
    *,
    mixins: list[Path] | None = None,
    task: str | None = None,
    name: str | None = None,
) -> dict[str, Any]:
    """Resolve ``harness_path`` + optional ``mixins`` (and optional ``task`` override) into a flat dict."""
    resolved_base = harness_path.expanduser().resolve()
    if mixins:
        extends_list = [
            str(resolved_base),
            *(str(m.expanduser().resolve()) for m in mixins),
        ]
        overlay: dict[str, Any] = {"extends": extends_list}
        if name:
            overlay["name"] = name
        flat = resolve_harness_dict(overlay, base_dir=resolved_base.parent)
    else:
        flat = resolve_harness_dict(resolved_base)
        if name:
            flat["name"] = name

    if task:
        from harbor_rua.harness import HarnessConfig

        compiler = DeclarativeHarnessCompiler(HarnessConfig.model_validate(flat))
        specialized = compiler.for_task(task)
        flat = specialized.config.model_dump(mode="json")
        flat.pop("extends", None)
        flat.pop("system_prompt_append", None)
        if not flat.get("remove_tools"):
            flat.pop("remove_tools", None)

    return flat


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Resolve a composite RUA harness YAML into a flat self-contained JSON/YAML dict."
    )
    parser.add_argument(
        "harness", type=Path, help="Path to base or preset harness YAML/JSON."
    )
    parser.add_argument(
        "--mixin",
        dest="mixins",
        action="append",
        type=Path,
        default=[],
        help="Optional mixin YAML/JSON to layer on top (repeatable).",
    )
    parser.add_argument(
        "--task",
        default=None,
        help="Optional task ID to pre-apply matching task_overrides.",
    )
    parser.add_argument(
        "--name",
        default=None,
        help="Optional override for the exported harness name.",
    )
    parser.add_argument(
        "--format",
        choices=("json", "yaml"),
        default="json",
        help="Output format (default: json).",
    )
    parser.add_argument(
        "--output",
        "-o",
        type=Path,
        default=None,
        help="Optional output file path (defaults to stdout).",
    )
    args = parser.parse_args(argv)

    flat = export_inline_harness(
        args.harness,
        mixins=args.mixins,
        task=args.task,
        name=args.name,
    )
    rendered = (
        json.dumps(flat, indent=2, ensure_ascii=False) + "\n"
        if args.format == "json"
        else yaml.safe_dump(flat, sort_keys=False, allow_unicode=True)
    )
    if args.output is not None:
        args.output.write_text(rendered, encoding="utf-8")
    else:
        sys.stdout.write(rendered)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
