import math, unittest, json
from analyze import read, records
from plan import ROOT, compile_route
from rolling_core import Controller
from motion_estimate import MotionEstimate


class CourseTests(unittest.TestCase):
    def test_default_unarmed(self):
        with self.assertRaises(ValueError):
            compile_route(
                json.loads(
                    (ROOT / "config/default_plan.json").read_text(encoding="utf8")
                )
            )

    def test_config(self):
        p = read("v53.json")
        self.assertAlmostEqual(
            sum(s["length_m"] for s in compile_route(p)["segments"]), 19.18
        )
        for k, v in [
            ("entry_speed_mps", 1.01),
            ("exit_hold_s", -0.01),
            ("corner_speed_mps", math.nan),
        ]:
            with self.assertRaises(ValueError):
                compile_route(dict(p, **{k: v}))

    def test_three_logged_runs(self):
        for r in read("results.json"):
            p = read("v53.json")
            p["segments"][10]["distance_m"] = r["leg11_m"]
            c = Controller(compile_route(p), 13)
            for row in records(r["run"]):
                v, w = float(row["measured_vx"]), float(row["measured_w"])
                cmd = c.step(
                    float(row["x"]),
                    float(row["y"]),
                    math.radians(float(row["imu_heading_deg"])),
                    float(row["elapsed"]),
                    abs(v) < 0.006 and abs(w) < 0.02,
                    (v, 0),
                )
                self.assertEqual(cmd[1], 0)
                self.assertAlmostEqual(cmd[0], float(row["cmd_vx"]), places=5)
                self.assertAlmostEqual(cmd[2], float(row["cmd_w"]), places=5)
            self.assertEqual(c.state, "done")

    def test_odom_jump(self):
        m = MotionEstimate()
        m.step(0, 0, 0.8, 0, 0, 0)
        x, y = m.step(0.05, 0, 0.8, 0, 10, 0)
        self.assertTrue(m.jump)
        self.assertAlmostEqual(x, 0.04)
        with self.assertRaises(RuntimeError):
            m.step(0.35, 0, 0.8, 0, 10, 0)


if __name__ == "__main__":
    unittest.main()
