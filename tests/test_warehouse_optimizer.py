from collections import deque
import contextlib
import io
import unittest

from warehouse_optimizer import optimize_warehouse_layout


class WarehouseOptimizerTests(unittest.TestCase):
    def test_returns_structured_optimal_result(self):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            result = optimize_warehouse_layout(
                use_custom_blueprint=True,
                custom_blueprint=["...", ".D.", "..."],
                prefer_straight_paths=False,
                time_limit_seconds=2,
                verbose=False,
            )

        self.assertEqual(buf.getvalue(), "")
        self.assertEqual(result["status"], "OPTIMAL")
        self.assertEqual(result["storage_count"], 8)
        self.assertEqual(result["layout"][1][1], "D")

    def test_straight_path_mode_solves_optimally(self):
        result = optimize_warehouse_layout(
            use_custom_blueprint=False,
            default_rows=5,
            default_cols=5,
            prefer_straight_paths=True,
            time_limit_seconds=5,
            verbose=False,
        )

        self.assertEqual(result["status"], "OPTIMAL")
        self.assertGreater(result["storage_count"], 0)
        self.assertGreater(result["straight_segment_count"], 0)

    def test_global_connectivity_and_rack_accessibility(self):
        blueprint = [
            ".....",
            ".XX..",
            ".....",
            "...X.",
            "..D..",
        ]
        result = optimize_warehouse_layout(
            use_custom_blueprint=True,
            custom_blueprint=blueprint,
            prefer_straight_paths=True,
            time_limit_seconds=5,
            verbose=False,
        )

        self.assertIn(result["status"], ("OPTIMAL", "FEASIBLE"))
        layout = result["layout"]
        rows, cols = len(layout), len(layout[0])

        # BFS from door 'D' using 4-directional movement across path/door cells
        door = (4, 2)
        visited_paths = {door}
        queue = deque([door])
        while queue:
            r, c = queue.popleft()
            for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                nr, nc = r + dr, c + dc
                if (
                    0 <= nr < rows
                    and 0 <= nc < cols
                    and (nr, nc) not in visited_paths
                    and layout[nr][nc] in (".", "D")
                ):
                    visited_paths.add((nr, nc))
                    queue.append((nr, nc))

        all_path_cells = {
            (r, c)
            for r in range(rows)
            for c in range(cols)
            if layout[r][c] in (".", "D")
        }
        # 1. No disconnected path islands
        self.assertEqual(visited_paths, all_path_cells)

        # 2. Every storage rack 'O' touches at least one reachable path in 8 directions
        for r in range(rows):
            for c in range(cols):
                if layout[r][c] == "O":
                    touches_reachable_path = any(
                        (r + dr, c + dc) in visited_paths
                        for dr in (-1, 0, 1)
                        for dc in (-1, 0, 1)
                        if not (dr == 0 and dc == 0)
                    )
                    self.assertTrue(
                        touches_reachable_path,
                        f"Storage unit at ({r}, {c}) has no adjacent reachable path",
                    )

    def test_infeasible_lower_bound_cut(self):
        result = optimize_warehouse_layout(
            use_custom_blueprint=True,
            custom_blueprint=["...", ".D.", "..."],
            prefer_straight_paths=False,
            continue_from_last_best=True,
            last_best_storage_count=9,
            time_limit_seconds=2,
            verbose=False,
        )

        self.assertEqual(result["status"], "INFEASIBLE")
        self.assertIsNone(result["layout"])

    def test_rejects_duplicate_doors(self):
        with self.assertRaisesRegex(ValueError, "exactly one door"):
            optimize_warehouse_layout(
                use_custom_blueprint=True,
                custom_blueprint=["..", "DD"],
                prefer_straight_paths=False,
                time_limit_seconds=1,
                verbose=False,
            )

    def test_rejects_non_rectangular_blueprints(self):
        with self.assertRaisesRegex(ValueError, "same length"):
            optimize_warehouse_layout(
                use_custom_blueprint=True,
                custom_blueprint=["...", ".D"],
                prefer_straight_paths=False,
                time_limit_seconds=1,
                verbose=False,
            )


if __name__ == "__main__":
    unittest.main()
