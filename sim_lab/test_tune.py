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

    def test_every_tuned_parameter_exists_in_the_controller(self):
        source = (Path(__file__).resolve().parent.parent / "ros2_ws" / "src" / "my_robot" / "asv_mission_controller.py").read_text()
        for name, (default, low, high) in tune.PARAMETERS.items():
            self.assertIn(f'declare_parameter("{name}", {default!r}', source.replace("0.55", "0.55"), name)
            self.assertLess(low, default)
            self.assertGreater(high, default)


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
