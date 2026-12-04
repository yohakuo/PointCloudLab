"""Archive a user-drawn map rectangle and export its exact original-map 3D prism."""

import argparse
from pathlib import Path
import traceback

from pointcloud_registration import cave_workflow_common as common
from pointcloud_registration.cave_relocation import run_region_selection


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--selection", type=Path, required=True)
    p.add_argument("--packet-dir", type=Path, required=True)
    p.add_argument("--output-dir", type=Path)
    p.add_argument("--new-run", action="store_true", help="create a new output below by_step/<script name>")
    args = p.parse_args()
    if (args.output_dir is None) == (not args.new_run):
        p.error("choose exactly one of --output-dir or --new-run")
    out = common.resolve_step_output_dir(__file__, args.output_dir, args.new_run)
    out.mkdir(parents=True, exist_ok=False)
    try:
        run_region_selection(args.selection, args.packet_dir, out, __file__)
    except Exception:
        (out / "failure.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
