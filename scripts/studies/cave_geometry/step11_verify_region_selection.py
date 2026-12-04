"""Independent original-map and user-selection checks for a revised cave candidate."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys
import traceback

from pointcloud_registration import cave_workflow_common as common
from pointcloud_registration.cave_relocation import verify_region_selection


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--run", type=Path, required=True)
    p.add_argument("--output-dir", type=Path)
    p.add_argument("--new-run", action="store_true", help="create a new output below by_step/<script name>")
    args = p.parse_args()
    if (args.output_dir is None) == (not args.new_run):
        p.error("choose exactly one of --output-dir or --new-run")
    out = common.resolve_step_output_dir(__file__, args.output_dir, args.new_run)
    out.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(Path(__file__), out / "verifier_source.py")
    record = {"at": datetime.now(common.TZ).isoformat(), "run": str(args.run.resolve()), "argv": [sys.executable, *sys.argv]}
    try:
        record["checks"] = verify_region_selection(args.run)
        record["status"] = "passed"
    except Exception:
        record["status"] = "failed"
        record["error"] = traceback.format_exc()
        raise
    finally:
        common.write_json(out / "verification.json", record)
    print(json.dumps(record, ensure_ascii=False, indent=2))
