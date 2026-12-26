"""Freeze a calibrated local plan and execute it in the foreground."""

import argparse
import hashlib
import json
import os
import sys
from plan import ROOT, compile_route

folder = ROOT / "frozen"
route = folder / "route.json"
files = [
    "course.py",
    "plan.py",
    "run_final.py",
    "rolling_core.py",
    "motion_estimate.py",
    "speed_profile.py",
    "differential_core.py",
    "frozen/route.json",
]


def hashes():
    return {
        name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in files
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["freeze", "check", "start", "stop"])
    args = parser.parse_args()
    if args.action == "stop":
        (ROOT / "STOP_REQUEST").write_text("manual stop")
        print("Stop requested. Verify the vehicle has stopped.")
        return
    manifest = folder / "manifest.json"
    if args.action == "freeze":
        path = ROOT / "config/plan.json"
        if not path.exists():
            parser.error("Save a calibrated plan in the web editor first.")
        plan = compile_route(json.loads(path.read_text(encoding="utf8")))
        if folder.exists():
            parser.error("Archive the existing frozen/ directory before replacing it.")
        folder.mkdir()
        route.write_text(
            json.dumps(plan, ensure_ascii=False, indent=2), encoding="utf8"
        )
        manifest.write_text(json.dumps(hashes(), indent=2))
        print("Frozen", len(plan["segments"]), "legs. No motion sent.")
        return
    if not manifest.exists() or json.loads(manifest.read_text()) != hashes():
        parser.error(
            "Missing or changed frozen plan or source. Verify files before refreezing."
        )
    cmd = [
        sys.executable,
        "-u",
        str(ROOT / "run_final.py"),
        "--route-json",
        str(route),
        "--full",
    ]
    if args.action == "start":
        if (ROOT / "STOP_REQUEST").exists():
            parser.error(
                "Stop latched. Confirm standstill and remove STOP_REQUEST manually."
            )
        cmd.append("--start")
    os.execv(sys.executable, cmd)


if __name__ == "__main__":
    main()
