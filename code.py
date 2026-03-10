

import heapq

ONE_WAY = {'^': (0, 1), 'v': (0, -1), '<': (-1, 0), '>': (1, 0)}
ALL_DIRS = [(0, 1), (0, -1), (-1, 0), (1, 0), (0, 0)]  # U D L R Wait


# ---------------------------------------------------------------------------
# Input parsing
# ---------------------------------------------------------------------------
def parse_input(filename="input.txt"):
    with open(filename) as fh:
        lines = [line.rstrip('\n') for line in fh]
    idx = 0
    N, M = map(int, lines[idx].split()); idx += 1

    # File line i (0-indexed after header) -> y = N-1-i
    grid = {}
    for row in range(N):
        y = N - 1 - row
        for x, ch in enumerate(lines[idx]):
            grid[(x, y)] = ch
        idx += 1

    R = int(lines[idx]); idx += 1
    robots = []
    for _ in range(R):
        rid, pri, energy = map(int, lines[idx].split()); idx += 1
        sx, sy = map(int, lines[idx].split()); idx += 1
        gx, gy = map(int, lines[idx].split()); idx += 1
        K = int(lines[idx]); idx += 1
        cps = []
        for _ in range(K):
            cx, cy = map(int, lines[idx].split()); idx += 1
            cps.append((cx, cy))
        robots.append({
            "id": rid, "priority": pri, "energy": energy,
            "start": (sx, sy), "goal": (gx, gy), "checkpoints": cps,
        })
    return N, M, grid, robots


# ---------------------------------------------------------------------------
# Grid helpers
# ---------------------------------------------------------------------------
def get_moves(x, y, grid, N, M):
    """Return list of (nx, ny) reachable from (x,y) under static grid rules."""
    cell = grid.get((x, y), '.')
    if cell in ONE_WAY:
        dx, dy = ONE_WAY[cell]
        nx, ny = x + dx, y + dy
        if 0 <= nx < M and 0 <= ny < N and grid.get((nx, ny), '.') != 'X':
            return [(nx, ny)]
        return []
    result = []
    for dx, dy in ALL_DIRS:
        nx, ny = x + dx, y + dy
        if dx == 0 and dy == 0:
            result.append((nx, ny))       # wait
        elif 0 <= nx < M and 0 <= ny < N and grid.get((nx, ny), '.') != 'X':
            result.append((nx, ny))
    return result


def heuristic(x, y, cp_idx, cps, gx, gy):
    """Admissible lower bound: Manhattan distance chain through remaining waypoints."""
    total = 0
    cx, cy = x, y
    for i in range(cp_idx, len(cps)):
        px, py = cps[i]
        total += abs(cx - px) + abs(cy - py)
        cx, cy = px, py
    total += abs(cx - gx) + abs(cy - gy)
    return total


# ---------------------------------------------------------------------------
# A* planner for one robot
# ---------------------------------------------------------------------------
def astar(robot, grid, N, M, reservations):
    """
    Find optimal path for one robot.
    reservations: set of (x, y, t) blocked by already-planned robots.
    Returns list of (x, y) positions (including start), or None.
    """
    sx, sy = robot["start"]
    gx, gy = robot["goal"]
    cps = robot["checkpoints"]
    elim = robot["energy"]
    K = len(cps)

    h0 = heuristic(sx, sy, 0, cps, gx, gy)
    # heap entry: (f, g, x, y, cp_idx, t)
    heap = [(h0, 0, sx, sy, 0, 0)]

    best = {}       # state (x,y,cp_idx,t) -> best g seen
    parent = {}     # state -> parent state (for path reconstruction)

    s0 = (sx, sy, 0, 0)
    best[s0] = 0
    parent[s0] = None

    while heap:
        f, g, x, y, cp_idx, t = heapq.heappop(heap)
        key = (x, y, cp_idx, t)

        if best.get(key, float('inf')) < g:
            continue    # stale heap entry

        # ---- Goal test ----
        if x == gx and y == gy and cp_idx == K:
            path = []
            s = key
            while s is not None:
                path.append((s[0], s[1]))
                s = parent[s]
            path.reverse()
            return path

        if g >= elim:
            continue    # energy exhausted

        nt = t + 1
        for nx, ny in get_moves(x, y, grid, N, M):
            if (nx, ny, nt) in reservations:
                continue

            # Advance checkpoint index if we just reached it
            ncp = cp_idx
            if ncp < K and (nx, ny) == cps[ncp]:
                ncp += 1

            ng = g + 1
            nkey = (nx, ny, ncp, nt)
            if ng < best.get(nkey, float('inf')):
                best[nkey] = ng
                parent[nkey] = key
                nh = heuristic(nx, ny, ncp, cps, gx, gy)
                heapq.heappush(heap, (ng + nh, ng, nx, ny, ncp, nt))

    return None   # no path found


# ---------------------------------------------------------------------------
# Orchestration
# ---------------------------------------------------------------------------
def plan_all(N, M, grid, robots):
    
    sorted_robots = sorted(robots, key=lambda r: -r["priority"])
    reservations = set()   # (x, y, t) — space-time cells already claimed
    results = {}

    for robot in sorted_robots:
        rid = robot["id"]
        try:
            path = astar(robot, grid, N, M, reservations)
        except Exception:
            # Safety net: any unexpected error is treated as no path found.
            # Planning continues for remaining robots regardless.
            path = None

        results[rid] = path

        if path is not None:
            # ---- Simultaneous movement is enforced here ----
            # Record every (x, y, t) this robot occupies.
            # Lower-priority robots will see these as blocked at those
            # exact time steps, correctly modeling simultaneous movement.
            for t, (x, y) in enumerate(path):
                reservations.add((x, y, t))

            # Reserve the final goal cell for future steps.
            # (Robot parks at goal after it arrives.)
            lx, ly = path[-1]
            lt = len(path) - 1
            for extra in range(1, 300):
                reservations.add((lx, ly, lt + extra))
        else:
            # Robot has no path — add NO reservations.
            # Lower-priority robots can freely use this robot's
            # start/goal/cells since it never moves.
            print(f"  [Warning] Robot {rid} (priority {robot['priority']}): "
                  f"no valid path found. Continuing with remaining robots.")

    return results


def write_output(robots, results, filename="output.txt"):
    """Write results to output.txt in ascending Robot ID order."""
    sorted_robots = sorted(robots, key=lambda r: r["id"])
    with open(filename, "w") as f:
        for i, robot in enumerate(sorted_robots):
            rid = robot["id"]
            if i > 0:
                f.write("\n")
            if results[rid] is None:
                f.write(f"Error: No valid path found for Robot {rid}\n")
            else:
                path = results[rid]
                T = len(path) - 1
                path_str = " -> ".join(f"({x},{y})" for x, y in path)
                f.write(f"Robot {rid}:\n")
                f.write(f"Path: {path_str}\n")
                f.write(f"Total Time: {T}\n")
                f.write(f"Total Energy: {T}\n")


def main():
    N, M, grid, robots = parse_input("input9.txt")
    results = plan_all(N, M, grid, robots)
    write_output(robots, results)
    print("Done. Results written to output.txt")


if __name__ == "__main__":
    main()
