"""Regenerate each preset in memory and check the model shipped to firmware."""
from dataclasses import replace
from pathlib import Path
import re
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import tinympc_to_crazyflie_adapter as adapter


# Independent expectations, including the historical lab model.
# name: (mass in mg, brushless, AI deck, Flow deck, guards)
EXPECTED = {
    "brushed": (29000, 0, 0, 0, 0),
    "brushless": (34000, 1, 0, 0, 0),
    "brushless-lab": (45000, 1, 1, 1, 1),
}
ARRAY = re.compile(r"float tinympc_generated_(\w+)\[\d+\] = \{([^}]+)\};")


def arrays(header):
    return {
        name: np.fromstring(values.strip().rstrip(",").replace("f", ""), sep=",")
        for name, values in ARRAY.findall(header)
    }


class ProfileTests(unittest.TestCase):
    def test_checked_in_profiles(self):
        self.assertEqual(set(adapter.PROFILES), set(EXPECTED))
        for name, expected in EXPECTED.items():
            with self.subTest(profile=name):
                problem = adapter.PROFILES[name]
                header = (adapter.PROFILE_DIR / name / "tinympc_generated_params.h").read_text()
                fields = ("MASS_MG", "IS_BRUSHLESS", "HAS_AIDECK", "HAS_FLOWDECK", "HAS_PROPELLER_GUARDS")
                for field, value in zip(fields, expected):
                    self.assertIn(f"#define TINYMPC_GENERATED_{field} {value}\n", header)

                # Different host compilers can round the Eigen cache differently.
                # Compare the C code exactly and every array numerically.
                regenerated = adapter.generate(problem)
                self.assertEqual(ARRAY.sub(r"\1", header), ARRAY.sub(r"\1", regenerated))
                saved = arrays(header)
                for field, values in arrays(regenerated).items():
                    self.assertTrue(np.all(np.isfinite(saved[field])))
                    np.testing.assert_allclose(saved[field], values, rtol=2e-6, atol=1e-7, err_msg=field)

                mass = expected[0] / 1e6
                np.testing.assert_allclose(saved["physical_hover_thrust"], [mass * 9.81 / 4] * 4)
                A = saved["A"].reshape(12, 12)
                B = saved["B"].reshape(12, 4)
                K = saved["Kinf"].reshape(4, 12)
                np.testing.assert_allclose(B[8], problem.model_dt_s / mass)
                closed_loop = A - B @ K
                np.testing.assert_allclose(saved["AmBKt"].reshape(12, 12), closed_loop.T, atol=1e-6)
                self.assertLess(max(abs(np.linalg.eigvals(closed_loop))), 1)

    def test_guards_change_translation_and_rotation(self):
        legs = adapter.PROFILES["brushless"]
        guards = replace(legs, propeller_guards=True)
        self.assertEqual(adapter.vehicle_mass_mg(guards), 37000)
        _, without, _ = adapter.linearize_discrete_model(legs)
        _, with_guards, _ = adapter.linearize_discrete_model(guards)
        np.testing.assert_allclose(with_guards[8], guards.model_dt_s / 0.037)
        self.assertTrue(np.all(np.abs(with_guards[9:]) < np.abs(without[9:])))

    def test_optional_decks(self):
        for model, base in (("brushed", 29000), ("brushless", 34000)):
            for deck, extra in (("none", 0), ("aideck", 4400), ("flowdeck", 1600), ("both", 6000)):
                problem = replace(adapter.PROFILES[model], deck=deck)
                self.assertEqual(adapter.vehicle_mass_mg(problem), base + extra)
                A, B, f = adapter.linearize_discrete_model(problem)
                np.testing.assert_allclose(f, 0, atol=1e-12)
                np.testing.assert_allclose(B[8], problem.model_dt_s * 1e6 / (base + extra))

    def test_invalid_combinations(self):
        for problem in (
            replace(adapter.PROFILES["brushless-lab"], deck="none"),
            replace(adapter.PROFILES["brushed"], propeller_guards=True),
            replace(adapter.PROFILES["brushless"], deck="unknown"),
        ):
            with self.assertRaises(ValueError):
                adapter.validate(problem)


if __name__ == "__main__":
    unittest.main()
