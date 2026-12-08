import argparse
import os
import time

from ortools.sat.python import cp_model

# ---------------------------------------------------------
# Callback Class: Real-time monitoring of Bounds & Progress
# ---------------------------------------------------------
class ProgressObserver(cp_model.CpSolverSolutionCallback):
    def __init__(self, storage_vars, straight_vars, start_time, prefer_straight_paths, verbose=True):
        cp_model.CpSolverSolutionCallback.__init__(self)
        self.__storage_vars = storage_vars
        self.__straight_vars = straight_vars
        self.__start_time = start_time
        self.__prefer_straight = prefer_straight_paths
        self.__verbose = verbose
        self.best_storage_count = -1
        self.best_straight_segments = -1
        self.last_upper_bound = float('inf')

    def on_solution_callback(self):
        elapsed = time.time() - self.__start_time

        # 1. Calculate actual Lower Bound (Incumbent Best Storage Units placed)
        current_storage = sum(self.Value(v) for v in self.__storage_vars)
        current_straight = sum(self.Value(v) for v in self.__straight_vars) if self.__prefer_straight else 0

        # This bounds the complete objective, not storage alone.
        current_upper_bound = self.BestObjectiveBound()

        # Trigger print if Lower Bound improves, Straightness improves, or Upper Bound tightens
        is_new_storage_record = current_storage > self.best_storage_count
        is_straighter_record = (
            self.__prefer_straight
            and current_storage == self.best_storage_count
            and current_straight > self.best_straight_segments
        )
        is_tighter_upper_bound = current_upper_bound < self.last_upper_bound

        if is_new_storage_record or is_straighter_record or is_tighter_upper_bound:
            self.best_storage_count = max(self.best_storage_count, current_storage)
            if current_storage == self.best_storage_count:
                self.best_straight_segments = max(self.best_straight_segments, current_straight)
            self.last_upper_bound = min(self.last_upper_bound, current_upper_bound)

            if self.__verbose:
                if self.__prefer_straight:
                    print(
                        f"[Time: {elapsed:5.1f}s] "
                        f"Update -> Storage Units: {self.best_storage_count:3d} | "
                        f"Objective Bound: {self.last_upper_bound:10.1f} | "
                        f"Straight Segments: {self.best_straight_segments}"
                    )
                else:
                    print(
                        f"[Time: {elapsed:5.1f}s] "
                        f"Update -> Storage Units: {self.best_storage_count:3d} | "
                        f"Objective Bound: {self.last_upper_bound:10.1f}"
                    )


# ---------------------------------------------------------
# Core Optimization Engine
# ---------------------------------------------------------
def optimize_warehouse_layout(
    use_custom_blueprint=False,
    custom_blueprint=None,
    default_rows=12,
    default_cols=17,
    prefer_straight_paths=True,
    continue_from_last_best=False,
    last_best_storage_count=0,
    time_limit_seconds=60,
    num_workers=None,
    verbose=True,
):
    def log(*args, **kwargs):
        if verbose:
            print(*args, **kwargs)

    if num_workers is not None and num_workers < 1:
        raise ValueError("Error: num_workers must be a positive integer.")

    # 1. Environment Initialization
    if use_custom_blueprint:
        log("\nInitializing custom warehouse blueprint with structural barriers...")
        if not custom_blueprint:
            raise ValueError("Error: 'custom_blueprint' matrix must be provided if 'use_custom_blueprint' is True.")
        if any(not isinstance(row, str) or not row for row in custom_blueprint):
            raise ValueError("Error: custom_blueprint must contain non-empty strings.")
        if any(len(row) != len(custom_blueprint[0]) for row in custom_blueprint):
            raise ValueError("Error: all custom_blueprint rows must have the same length.")
        blueprint = [list(row) for row in custom_blueprint]
        rows = len(blueprint)
        cols = len(blueprint[0])
        invalid_cells = {
            cell for row in blueprint for cell in row
            if cell not in {'.', 'X', 'D'}
        }
        if invalid_cells:
            raise ValueError(
                f"Error: custom_blueprint contains invalid cell types: {sorted(invalid_cells)}. "
                "Use '.', 'X', or 'D'."
            )
    else:
        log(f"\nInitializing default empty warehouse ({default_rows}x{default_cols})...")
        if default_rows < 1 or default_cols < 1:
            raise ValueError("Error: default_rows and default_cols must be positive integers.")
        rows = default_rows
        cols = default_cols
        blueprint = [['.' for _ in range(cols)] for _ in range(rows)]
        # Default door placement: bottom edge, center column
        door_r = rows - 1
        door_c = cols // 2
        blueprint[door_r][door_c] = 'D'

    door_locations = [
        (r, c)
        for r in range(rows)
        for c in range(cols)
        if blueprint[r][c] == 'D'
    ]
    if len(door_locations) != 1:
        raise ValueError(
            f"Error: Blueprint must contain exactly one door labeled 'D'; "
            f"found {len(door_locations)}."
        )

    mode_label = "ENABLED (Minimize Corners / Maximize Straight Aisles)" if prefer_straight_paths else "DISABLED (Capacity Only)"
    log(f"Straight Path Optimization: {mode_label}")

    start_time = time.time()
    model = cp_model.CpModel()

    # 2. Decision Variables Definition
    # S[r, c] = 1 if the cell contains a Storage Unit, 0 otherwise
    # P[r, c] = 1 if the cell is a walking Path, 0 otherwise
    # D[r, c] = Path distance from the main door (used to enforce global connectivity)
    S, P, D = {}, {}, {}
    max_dist = rows * cols
    door_r, door_c = -1, -1
    barrier_count = 0

    for r in range(rows):
        for c in range(cols):
            S[r, c] = model.NewBoolVar(f'S_{r}_{c}')
            P[r, c] = model.NewBoolVar(f'P_{r}_{c}')
            D[r, c] = model.NewIntVar(0, max_dist, f'D_{r}_{c}')

            # Constraint: A single cell cannot be both a Storage Unit and a Path
            model.Add(S[r, c] + P[r, c] <= 1)

            # Parse the blueprint for barriers and door coordinates
            cell_type = blueprint[r][c]
            if cell_type == 'X':
                model.Add(S[r, c] == 0)
                model.Add(P[r, c] == 0)
                barrier_count += 1
            elif cell_type == 'D':
                door_r, door_c = r, c

    if door_r == -1:
        raise ValueError("Error: Blueprint must contain exactly one door labeled 'D'.")

    # Theoretical Trivial Geometric Ceiling (Total cells - Door - Barriers)
    trivial_geometric_bound = (rows * cols) - 1 - barrier_count
    log(f"Static Geometric Ceiling (Total Usable Cells): {trivial_geometric_bound} / {rows * cols}")

    # 3. Door Origin Constraints
    model.Add(P[door_r, door_c] == 1)
    model.Add(D[door_r, door_c] == 0)

    # 4. Storage Accessibility Constraint
    # Every storage unit must have at least one adjacent path (8-directional)
    for r in range(rows):
        for c in range(cols):
            if blueprint[r][c] == 'X':
                continue

            neighbors_8 = []
            for dr in [-1, 0, 1]:
                for dc in [-1, 0, 1]:
                    if dr == 0 and dc == 0:
                        continue
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < rows and 0 <= nc < cols:
                        neighbors_8.append(P[nr, nc])

            if neighbors_8:
                model.Add(sum(neighbors_8) >= 1).OnlyEnforceIf(S[r, c])

    # 5. Global Connectivity Constraint
    # Ensures no "island" paths are created. All paths must trace back to the main door.
    for r in range(rows):
        for c in range(cols):
            if (r == door_r and c == door_c) or blueprint[r][c] == 'X':
                continue

            # Only 4-directional movement is allowed for connectivity (Up, Down, Left, Right)
            neighbors_4 = []
            for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                nr, nc = r + dr, c + dc
                if 0 <= nr < rows and 0 <= nc < cols and blueprint[nr][nc] != 'X':
                    neighbors_4.append((nr, nc))

            is_parent = []
            for nr, nc in neighbors_4:
                parent_var = model.NewBoolVar(f'parent_{r}_{c}_{nr}_{nc}')
                is_parent.append(parent_var)

                model.Add(P[nr, nc] == 1).OnlyEnforceIf(parent_var)
                model.Add(D[r, c] == D[nr, nc] + 1).OnlyEnforceIf(parent_var)

            model.AddExactlyOne(is_parent).OnlyEnforceIf(P[r, c])
            model.Add(sum(is_parent) == 0).OnlyEnforceIf(P[r, c].Not())
            model.Add(D[r, c] == 0).OnlyEnforceIf(P[r, c].Not())

    # 6. Hard Lower-Bound Cut (Solution B: Continue from Last Best Score)
    storage_vars_list = [S[r, c] for r in range(rows) for c in range(cols)]
    if continue_from_last_best and last_best_storage_count > 0:
        log(
            f"Hard Lower-Bound Cut ACTIVE: Enforcing total storage units >= {last_best_storage_count}"
        )
        model.Add(sum(storage_vars_list) >= last_best_storage_count)
    else:
        log("Hard Lower-Bound Cut: DISABLED (Searching from scratch)")

    # 7. Objective Function (Hierarchical Multi-Objective Optimization)
    path_vars_list = [P[r, c] for r in range(rows) for c in range(cols)]
    straight_segment_vars = []

    if prefer_straight_paths:
        # Identify 3-cell collinear horizontal and vertical path segments
        for r in range(rows):
            for c in range(cols):
                if blueprint[r][c] == 'X':
                    continue
                # Horizontal straight triplet: (r, c-1), (r, c), (r, c+1)
                if 0 <= c - 1 and c + 1 < cols:
                    h_var = model.NewBoolVar(f'H_straight_{r}_{c}')
                    model.AddBoolAnd([P[r, c - 1], P[r, c], P[r, c + 1]]).OnlyEnforceIf(h_var)
                    model.AddBoolOr([P[r, c - 1].Not(), P[r, c].Not(), P[r, c + 1].Not()]).OnlyEnforceIf(h_var.Not())
                    straight_segment_vars.append(h_var)

                # Vertical straight triplet: (r-1, c), (r, c), (r+1, c)
                if 0 <= r - 1 and r + 1 < rows:
                    v_var = model.NewBoolVar(f'V_straight_{r}_{c}')
                    model.AddBoolAnd([P[r - 1, c], P[r, c], P[r + 1, c]]).OnlyEnforceIf(v_var)
                    model.AddBoolOr([P[r - 1, c].Not(), P[r, c].Not(), P[r + 1, c].Not()]).OnlyEnforceIf(v_var.Not())
                    straight_segment_vars.append(v_var)

        W_STRAIGHT = 50
        W_PATH_PENALTY = 120
        W_DIST_PENALTY = 1
        total_cells = rows * cols
        max_secondary_swing = (
            2 * W_STRAIGHT * total_cells
            + W_PATH_PENALTY * total_cells
            + W_DIST_PENALTY * (total_cells * (total_cells - 1) // 2)
        )
        W_STORAGE = max(100_000, max_secondary_swing + 1)

        model.Maximize(
            W_STORAGE * sum(storage_vars_list)
            + W_STRAIGHT * sum(straight_segment_vars)
            - W_PATH_PENALTY * sum(path_vars_list)
            - W_DIST_PENALTY * sum(D[r, c] for r in range(rows) for c in range(cols))
        )
    else:
        # Pure Capacity Maximization
        model.Maximize(sum(storage_vars_list))

    # 8. Solver Configuration & Execution
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = time_limit_seconds
    solver.parameters.num_search_workers = (
        num_workers if num_workers is not None else (os.cpu_count() or 1)
    )

    log("\n--- Optimization Started (Real-Time Bound Telemetry) ---")
    if verbose:
        observer = ProgressObserver(
            storage_vars=storage_vars_list,
            straight_vars=straight_segment_vars,
            start_time=start_time,
            prefer_straight_paths=prefer_straight_paths,
            verbose=True,
        )
        status = solver.Solve(model, observer)
    else:
        status = solver.Solve(model)
    end_time = time.time()

    log(f"\nOptimization finished in {end_time - start_time:.2f} seconds.")

    # 9. Result Visualization (Human-Readable & Machine-Readable Formats)
    if status in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        status_msg = "OPTIMAL (objective proven)" if status == cp_model.OPTIMAL else "FEASIBLE (time limit or search limit reached)"
        total_storage = sum(solver.Value(S[r, c]) for r in range(rows) for c in range(cols))
        total_paths = sum(solver.Value(P[r, c]) for r in range(rows) for c in range(cols))
        total_straight = sum(solver.Value(v) for v in straight_segment_vars) if prefer_straight_paths else 0

        final_objective_bound = solver.BestObjectiveBound()

        log(f"Status: {status_msg}")
        log(f"🥇 Final Storage Units Placed: {total_storage} / {rows * cols}")
        log(f"🎯 Final Solver Objective Bound: {final_objective_bound:.1f}")
        if prefer_straight_paths:
            log(f"📏 Ergonomic Telemetry: {total_straight} Straight Aisle Segments | {total_paths} Total Path Tiles\n")
        else:
            log()

        # 9A. Human-Readable Format
        log("=========================================================")
        log("1. HUMAN-READABLE VISUALIZATION")
        log("Legend: [O] = Storage Unit, [.] = Path, [D] = Door, [X] = Barrier")
        log("=========================================================\n")

        machine_solved_rows = []
        machine_blueprint_rows = []

        for r in range(rows):
            human_row_str = ""
            solved_row_chars = []
            blueprint_row_chars = []

            for c in range(cols):
                if r == door_r and c == door_c:
                    human_row_str += "[D]"
                    solved_row_chars.append('D')
                    blueprint_row_chars.append('D')
                elif blueprint[r][c] == 'X':
                    human_row_str += "[X]"
                    solved_row_chars.append('X')
                    blueprint_row_chars.append('X')
                elif solver.Value(S[r, c]) == 1:
                    human_row_str += "[O]"
                    solved_row_chars.append('O')
                    blueprint_row_chars.append('.')
                elif solver.Value(P[r, c]) == 1:
                    human_row_str += " . "
                    solved_row_chars.append('.')
                    blueprint_row_chars.append('.')
                else:
                    human_row_str += "   "
                    solved_row_chars.append(' ')
                    blueprint_row_chars.append('.')

            log(human_row_str)
            machine_solved_rows.append("".join(solved_row_chars))
            machine_blueprint_rows.append("".join(blueprint_row_chars))

        # 9B. Machine-Readable Array Format (Copy-Paste Ready)
        log("\n=========================================================")
        log("2. MACHINE-READABLE FORMAT (Copy-Paste Ready for Python)")
        log("=========================================================\n")

        log("# A) Reusable Floorplan Blueprint ('.'=Empty, 'X'=Barrier, 'D'=Door):")
        log("    CUSTOM_BLUEPRINT = [")
        for i, row_str in enumerate(machine_blueprint_rows):
            comma = "," if i < len(machine_blueprint_rows) - 1 else ""
            log(f'        "{row_str}"{comma}')
        log("    ]\n")

        log("# B) Solved Layout Matrix ('O'=Storage, '.'=Path, 'X'=Barrier, 'D'=Door):")
        log("    SOLVED_LAYOUT_MATRIX = [")
        for i, row_str in enumerate(machine_solved_rows):
            comma = "," if i < len(machine_solved_rows) - 1 else ""
            log(f'        "{row_str}"{comma}')
        log("    ]")

        return {
            "status": "OPTIMAL" if status == cp_model.OPTIMAL else "FEASIBLE",
            "storage_count": total_storage,
            "path_count": total_paths,
            "straight_segment_count": total_straight,
            "objective_value": solver.ObjectiveValue(),
            "objective_bound": final_objective_bound,
            "solve_time_seconds": end_time - start_time,
            "blueprint": ["".join(row) for row in blueprint],
            "layout": machine_solved_rows,
        }

    elif status == cp_model.INFEASIBLE:
        log("Status: INFEASIBLE (Mathematically Impossible)")
        if continue_from_last_best:
            log(
                f"⚠️ Diagnostic: Your hard-coded LAST_BEST_STORAGE_COUNT ({last_best_storage_count}) "
                "exceeds the physical maximum capacity of this warehouse layout. "
                "Please lower LAST_BEST_STORAGE_COUNT or set CONTINUE_FROM_LAST_BEST = False."
            )
        return {
            "status": "INFEASIBLE",
            "storage_count": 0,
            "path_count": 0,
            "straight_segment_count": 0,
            "objective_value": None,
            "objective_bound": None,
            "solve_time_seconds": end_time - start_time,
            "blueprint": ["".join(row) for row in blueprint],
            "layout": None,
        }
    else:
        log("No solution found within the specified time limit.")
        if continue_from_last_best:
            log(
                f"⚠️ Diagnostic: Could not find a layout with >= {last_best_storage_count} units within {time_limit_seconds}s. "
                "Try increasing TIME_LIMIT_SEC or lowering LAST_BEST_STORAGE_COUNT."
            )
        return {
            "status": "UNKNOWN",
            "storage_count": None,
            "path_count": None,
            "straight_segment_count": None,
            "objective_value": None,
            "objective_bound": None,
            "solve_time_seconds": end_time - start_time,
            "blueprint": ["".join(row) for row in blueprint],
            "layout": None,
        }


# ---------------------------------------------------------
# Application Entry Point (Direct Configuration)
# ---------------------------------------------------------
if __name__ == "__main__":

    # =====================================================
    # CONFIGURATION BLOCK (Modify parameters directly here)
    # =====================================================

    # 1. Blueprint Mode:
    # Set to True to use CUSTOM_BLUEPRINT below, or False for a default empty rectangular room
    USE_CUSTOM_BLUEPRINT = False

    # 2. Ergonomic Mode: True to prioritize straight aisles and minimize corners
    PREFER_STRAIGHT_PATHS = True

    # 3. Solution B (Hard Lower-Bound Cut):
    # Set CONTINUE_FROM_LAST_BEST = True to force the solver to only accept layouts
    # with at least LAST_BEST_STORAGE_COUNT storage units.
    CONTINUE_FROM_LAST_BEST = False
    LAST_BEST_STORAGE_COUNT = 67

    # 4. Dimensions for the default empty room (Ignored if USE_CUSTOM_BLUEPRINT is True)
    DEFAULT_ROWS = 12
    DEFAULT_COLS = 17

    # 5. Computational time limit in seconds
    TIME_LIMIT_SEC = 60

    # 6. Blueprint for custom layout (Used when USE_CUSTOM_BLUEPRINT is True):
    # '.' = Empty Space, 'X' = Barrier/Wall, 'D' = Main Door (Must have exactly one 'D')
    CUSTOM_BLUEPRINT = [
        ".......",
        ".XX....",
        ".XX....",
        ".......",
        "....X..",
        "....X..",
        "...D..."
    ]

    # =====================================================
    # CLI ARGUMENT PARSING & EXECUTION
    # =====================================================
    parser = argparse.ArgumentParser(
        description="Warehouse Spatial Layout & Ergonomic Aisle Optimizer (CP-SAT)"
    )
    parser.add_argument(
        "--rows",
        type=int,
        default=DEFAULT_ROWS,
        help=f"Rows for default empty warehouse (default: {DEFAULT_ROWS})",
    )
    parser.add_argument(
        "--cols",
        type=int,
        default=DEFAULT_COLS,
        help=f"Columns for default empty warehouse (default: {DEFAULT_COLS})",
    )
    parser.add_argument(
        "--time-limit",
        type=float,
        default=TIME_LIMIT_SEC,
        help=f"Solver time limit in seconds (default: {TIME_LIMIT_SEC})",
    )
    parser.add_argument(
        "--custom",
        action=argparse.BooleanOptionalAction,
        default=USE_CUSTOM_BLUEPRINT,
        help="Use CUSTOM_BLUEPRINT instead of an empty rectangular warehouse",
    )
    parser.add_argument(
        "--straight",
        action=argparse.BooleanOptionalAction,
        default=PREFER_STRAIGHT_PATHS,
        help="Prioritize straight aisles and minimize corners (default: enabled)",
    )
    parser.add_argument(
        "--min-storage",
        type=int,
        default=None,
        help="Enforce a hard lower-bound cut on minimum storage units",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=None,
        help="Number of parallel CP-SAT search workers (default: auto CPU count)",
    )
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Suppress console telemetry and visualization output",
    )
    args = parser.parse_args()

    use_min_storage = (
        True if args.min_storage is not None else CONTINUE_FROM_LAST_BEST
    )
    min_storage_target = (
        args.min_storage if args.min_storage is not None else LAST_BEST_STORAGE_COUNT
    )

    optimize_warehouse_layout(
        use_custom_blueprint=args.custom,
        custom_blueprint=CUSTOM_BLUEPRINT,
        default_rows=args.rows,
        default_cols=args.cols,
        prefer_straight_paths=args.straight,
        continue_from_last_best=use_min_storage,
        last_best_storage_count=min_storage_target,
        time_limit_seconds=args.time_limit,
        num_workers=args.workers,
        verbose=not args.quiet,
    )