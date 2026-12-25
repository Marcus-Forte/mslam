"""`rerun-importer-mslam`: Rerun calls it with every file it is asked to open, and shows what it writes to stdout.

It takes the run.json of a saved run. For a folder Rerun's own importer would load the files as well, all of them at
the origin, so a folder is left to that one.
"""

import argparse
import sys
from pathlib import Path

import rerun as rr

from run_viewer.log_run import log_run
from run_viewer.run_folder import RunError, read_info, read_run

APPLICATION_ID = "mslam_run"


def main() -> None:
    parser = argparse.ArgumentParser(description="Rerun importer for the run.json of a run saved by mslam")
    parser.add_argument("path", type=Path)
    parser.add_argument("--recording-id")
    # Rerun passes more options, and may add some.
    args, _ = parser.parse_known_args()

    if args.path.name != "run.json" or not args.path.is_file():
        sys.exit(rr.EXTERNAL_IMPORTER_INCOMPATIBLE_EXIT_CODE)
    try:
        info = read_info(args.path)
        if info is None:
            sys.exit(rr.EXTERNAL_IMPORTER_INCOMPATIBLE_EXIT_CODE)
        run = read_run(args.path.parent, info)
        # One application for all runs: they share the layout, and a change to it stays for the next run.
        rr.init(APPLICATION_ID, recording_id=args.recording_id)
        rr.stdout()
        log_run(run)
    except RunError as error:
        sys.exit(f"rerun-importer-mslam: {error}")
