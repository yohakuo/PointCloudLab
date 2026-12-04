"""Freeze the reviewed new worksets and prepare a 2D manual-picking page; no solver."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import traceback

from pointcloud_registration import cave_workflow_common as common
from pointcloud_registration.cave_manual_catalog import run_prepare_manual_points_2d, validate_source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--proposal", type=Path, required=True)
    parser.add_argument("--authorization-text", required=True)
    parser.add_argument(
        "--import-pairs",
        type=Path,
        help="copy and verify archived user pairs with explicit provenance; does not claim new page selection",
    )
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--new-run", action="store_true", help="create a new output below by_step/<script name>")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    if not args.authorization_text.strip():
        parser.error("explicit user instruction required")
    if args.check:
        if args.output_dir is not None or args.new_run:
            parser.error("--check cannot create an output; omit --output-dir and --new-run")
    elif (args.output_dir is None) == (not args.new_run):
        parser.error("choose exactly one of --output-dir or --new-run")
    cfg, work = validate_source(args.proposal)
    if args.check:
        print(json.dumps({"status": "source_valid_not_written"}))
        return
    out = common.resolve_step_output_dir(__file__, args.output_dir, args.new_run)
    out.mkdir(parents=True, exist_ok=False)
    try:
        run_prepare_manual_points_2d(args.proposal.resolve(), out, args.authorization_text, cfg, work, __file__, args.import_pairs)
    except Exception:
        (out / "failure.txt").write_text(traceback.format_exc(), encoding="utf-8")
        common.write_json(out / "completion.json", {"status": "failed_partial_outputs_preserved", "registration_executed": False})
        raise


if __name__ == "__main__":
    main()
