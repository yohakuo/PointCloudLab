"""Read-only numerical/catalog verification for the stage-2 manual picker."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys
import traceback

from pointcloud_registration import cave_workflow_common as common
from pointcloud_registration.cave_manual_catalog import verify_point_catalog


def main():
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
    record = {
        "at": datetime.now(common.TZ).isoformat(),
        "run": str(args.run.resolve()),
        "argv": [sys.executable, *sys.argv],
        "source_sha256": common.sha256_file(Path(__file__)),
    }
    try:
        record["checks"] = verify_point_catalog(args.run.resolve())
        record["status"] = "passed_point_catalog_verification_not_manual_correspondence_or_browser_validation"
    except Exception:
        record["status"] = "failed"
        record["error"] = traceback.format_exc()
        raise
    finally:
        common.write_json(out / "verification.json", record)
    print(json.dumps(record, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
