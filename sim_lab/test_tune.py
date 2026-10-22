import json
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tune


def clean_summary(seconds=190.0, offset=0.04):
    return {
        "checks": {"all_gates_passed": True, "no_ball_contact": True},
        "meta": {"sim_seconds": seconds, "real_time_factor": 0.8},
        "ball_contacts": 0, "max_center_offset_m": offset, "final_state": "FINISHED",
        "gates_passed": "10/10", "duration_s": seconds,
    }


class CostTests(unittest.TestCase):
    def test_a_clean_run_costs_about_its_duration(self):
        cost, parts = tune.cost_from_summary(clean_summary())
        self.assertAlmostEqual(cost, 190.0 + 100 * 0.04)
        self.assertEqual(parts["failed"], [])

    def test_failed_checks_and_contacts_cost_far_more_than_speed_gains(self):
        slow_clean = tune.cost_from_summary(clean_summary(seconds=230.0))[0]
        fast = clean_summary(seconds=150.0)
        fast["checks"]["no_ball_contact"] = False
        fast["ball_contacts"] = 1
        self.assertGreater(tune.cost_from_summary(fast)[0], slow_clean)

    def test_an_unfinished_run_is_worse_than_any_finished_one(self):
        unfinished = clean_summary(seconds=300.0)
        unfinished.update(final_state="FOLLOW_ROUTE", gates_passed="6/10")
        unfinished["checks"]["all_gates_passed"] = False
        self.assertGreater(tune.cost_from_summary(unfinished)[0], 700.0)

    def test_a_missing_summary_is_the_worst_case(self):
        self.assertEqual(tune.cost_from_summary(None)[0], 2000.0)


def write_trajectory(path, points, steps=None):
    header = "t,x,y,yaw,cmd_v,cmd_w,mode,pair_error,mission_state,gate_event,n_red,n_green,vision_age,est_x,est_y,est_yaw,imu_yaw,mission_step"
    lines = [header]
    for index, (x, y, yaw) in enumerate(points):
        step = steps[index] if steps else ""
        lines.append(f"{index * 0.05},{x},{y},{yaw},0,0,TRACK,0,FOLLOW_ROUTE,,0,0,0,0,0,0,0,{step}")
    Path(path).write_text("\n".join(lines) + "\n")


class SmoothTests(unittest.TestCase):
    def setUp(self):
        import tempfile
        self.dir = Path(tempfile.mkdtemp())

    def test_a_straight_run_has_no_turn(self):
        write_trajectory(self.dir / "t.csv", [(0.05 * i, 0.0, 0.0) for i in range(100)])
        self.assertAlmostEqual(tune.sharpest_turn(self.dir / "t.csv"), 0.0)

    def test_a_corner_inside_one_meter_is_measured(self):
        points = [(0.05 * i, 0.0, 0.0) for i in range(20)]
        points += [(1.0 + 0.05 * i, 0.0, min(0.1 * (i + 1), 1.2)) for i in range(20)]
        write_trajectory(self.dir / "t.csv", points)
        self.assertGreater(tune.sharpest_turn(self.dir / "t.csv"), 1.0)

    def test_the_same_heading_change_spread_over_more_than_a_meter_is_not_counted(self):
        points = [(0.05 * i, 0.0, 1.2 * i / 79) for i in range(80)]  # 1.2 rad over 3.95 m
        write_trajectory(self.dir / "t.csv", points)
        self.assertLess(tune.sharpest_turn(self.dir / "t.csv"), 0.4)

    def test_pivot_steps_are_left_out_and_never_bridged(self):
        points = [(0.0, 0.0, 0.0)] * 5 + [(0.0, 0.0, 1.5)] * 5 + [(0.0, 0.0, 3.0)] * 5
        steps = [""] * 5 + ["G11:face"] * 5 + [""] * 5
        write_trajectory(self.dir / "t.csv", points, steps)
        self.assertAlmostEqual(tune.sharpest_turn(self.dir / "t.csv"), 0.0)

    def test_missing_trajectory_is_none_and_the_smooth_term_only_applies_when_asked(self):
        self.assertIsNone(tune.sharpest_turn(self.dir / "missing.csv"))
        summary = clean_summary()
        summary["sharpest_turn_rad"] = 0.95
        plain = tune.cost_from_summary(summary)[0]
        smooth = tune.cost_from_summary(summary, smooth=True)[0]
        self.assertAlmostEqual(smooth - plain, tune.SMOOTH_WEIGHT * (0.95 - tune.SMOOTH_MARGIN_FROM))
        summary["sharpest_turn_rad"] = 0.5
        self.assertEqual(tune.cost_from_summary(summary, smooth=True)[0], plain)

    def test_an_overlay_file_is_read_back(self):
        path = self.dir / "o.yaml"
        path.write_text("asv_mission_controller:\n  ros__parameters:\n    route_guidance: true\n"
                        + "".join(f"    {k}: {v[0]}\n" for k, v in tune.PARAMETERS.items()))
        self.assertEqual(tune.load_overlay(path), {k: float(v[0]) for k, v in tune.PARAMETERS.items()})
        path.write_text("asv_mission_controller:\n  ros__parameters:\n    cruise_speed: 0.6\n")
        with self.assertRaises(SystemExit):
            tune.load_overlay(path)


class ParameterTests(unittest.TestCase):
    def test_defaults_map_into_the_unit_cube_and_back(self):
        for name, unit in zip(tune.PARAMETERS, tune.defaults_unit()):
            self.assertTrue(0.0 < unit < 1.0, name)
        params = tune.unit_to_params(tune.defaults_unit())
        for name, value in params.items():
            self.assertAlmostEqual(value, tune.PARAMETERS[name][0], places=3)

    def test_params_string_always_turns_route_guidance_on(self):
        text = tune.params_string({"cruise_speed": 0.5})
        self.assertEqual(text, "route_guidance=true,cruise_speed=0.5")

    def test_bounds_are_clipped(self):
        self.assertEqual(tune.to_value("cruise_speed", 2.0), tune.PARAMETERS["cruise_speed"][2])
        self.assertEqual(tune.to_value("cruise_speed", -1.0), tune.PARAMETERS["cruise_speed"][1])

    def test_the_controller_defaults_are_the_applied_tuning_result(self):
        root = Path(__file__).resolve().parent
        source = (root.parent / "ros2_ws" / "src" / "my_robot" / "asv_mission_controller.py").read_text()
        applied = tune.load_overlay(root / "tuning" / "b" / "recommended_params.yaml")
        for name, (_before, low, high) in tune.PARAMETERS.items():
            self.assertIn(f'declare_parameter("{name}", {applied[name]!r})', source, name)
            self.assertLessEqual(low, applied[name], name)
            self.assertGreaterEqual(high, applied[name], name)


class SepCmaTests(unittest.TestCase):
    def test_candidates_stay_inside_the_unit_cube(self):
        es = tune.SepCMA([0.5] * 4, sigma=0.4, popsize=8, seed=3)
        for _ in range(5):
            points = es.ask()
            self.assertTrue(all(0.0 <= v <= 1.0 for p in points for v in p))
            es.tell(points, [sum((v - 0.2) ** 2 for v in p) for p in points])

    def test_it_converges_on_a_quadratic(self):
        target = [0.2, 0.7, 0.4, 0.9, 0.1, 0.5]
        es = tune.SepCMA([0.5] * 6, sigma=0.2, popsize=8, seed=5)
        for _ in range(60):
            points = es.ask()
            es.tell(points, [sum((a - b) ** 2 for a, b in zip(p, target)) for p in points])
        self.assertLess(math.dist(es.mean, target), 0.1)

    def test_state_round_trips_and_generation_seeds_are_reproducible(self):
        es = tune.SepCMA([0.5] * 3, popsize=6, seed=2)
        first = es.ask()
        self.assertEqual(first, tune.SepCMA([0.5] * 3, popsize=6, seed=2).ask())
        es.tell(first, [sum(p) for p in first])
        copy = tune.SepCMA([0.5] * 3, popsize=6, seed=2)
        copy.load(json.loads(json.dumps(es.state())))
        self.assertEqual(copy.ask(), es.ask())


if __name__ == "__main__":
    unittest.main()
