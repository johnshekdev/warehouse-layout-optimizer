import unittest

from warehouse_optimizer import optimize_warehouse_layout


class WarehouseOptimizerTests(unittest.TestCase):
    def test_returns_structured_optimal_result(self):
        result = optimize_warehouse_layout(
            use_custom_blueprint=True,
            custom_blueprint=["...", ".D.", "..."],
            prefer_straight_paths=False,
            time_limit_seconds=2,
        )

        self.assertEqual(result["status"], "OPTIMAL")
        self.assertEqual(result["storage_count"], 8)
        self.assertEqual(result["layout"][1][1], "D")

    def test_rejects_duplicate_doors(self):
        with self.assertRaisesRegex(ValueError, "exactly one door"):
            optimize_warehouse_layout(
                use_custom_blueprint=True,
                custom_blueprint=["..", "DD"],
                prefer_straight_paths=False,
                time_limit_seconds=1,
            )

    def test_rejects_non_rectangular_blueprints(self):
        with self.assertRaisesRegex(ValueError, "same length"):
            optimize_warehouse_layout(
                use_custom_blueprint=True,
                custom_blueprint=["...", ".D"],
                prefer_straight_paths=False,
                time_limit_seconds=1,
            )


if __name__ == "__main__":
    unittest.main()
