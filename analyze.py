"""Offline analysis of the three anonymized runs. No ROS dependencies."""

import csv, json, statistics
from pathlib import Path
from plan import compile_route

root = Path(__file__).resolve().parent / "examples"


def read(name):
    return json.loads((root / name).read_text(encoding="utf8"))


def records(n):
    with (root / ("run%d.csv" % n)).open(encoding="utf8") as f:
        return list(csv.DictReader(f))


if __name__ == "__main__":
    route = compile_route(read("v53.json"))
    print(
        "Locked route: %d legs, %.2f m"
        % (len(route["segments"]), sum(x["length_m"] for x in route["segments"]))
    )
    times = []
    for result in read("results.json"):
        n = result["run"]
        rows = records(n)
        times.append(result["elapsed_s"])
        assert (
            rows[-1]["state"] == "done"
            and int(rows[-1]["segment"]) == result["completed"] == 13
        )
        jumps = sum(int(row["raw_jump"]) for row in rows)
        assert jumps == result["odom_jump_count"]
        arc = statistics.mean(
            float(row["measured_vx"]) for row in rows if row["state"] == "arc"
        )
        print(
            "Run %d | leg 11 %.2f m | %.3f s | mean arc %.3f m/s | jumps %d"
            % (n, result["leg11_m"], times[-1], arc, jumps)
        )
    print(
        "Mean %.3f s | range %.3f s" % (statistics.mean(times), max(times) - min(times))
    )
