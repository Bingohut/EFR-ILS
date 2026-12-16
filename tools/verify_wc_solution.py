"""Independent verifier for WC (Wang & Chen) VRPSPDTW solutions.

The JD line has verify_jd_solution.py; the WC line has only wc_bks.py, which
reads the header "Solution: <vehicles> <cost>" and trusts it. This verifier
re-derives everything from the instance file, sharing no code with the engine
(the same discipline as the JD verifier):

  coverage   : every customer 1..n exactly once, depot only at route ends
  fleet      : route count <= VEHICLE NUMBER of the instance
  load       : vehicle leaves with the route's total delivery, then
               load -= delivery, load += pickup at each stop, load <= capacity
  time       : arrive = prev_departure + travel, start = max(arrive, ready),
               require arrive <= due at every stop and at the depot return
  distance   : Euclidean distances recomputed from the coordinates and
               compared with the cost in the solution header

Usage:
  python verify_wc_solution.py <instance.txt> <solution.txt>
  python verify_wc_solution.py --all          # every published WC solution
"""
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).parent
RX_HEAD = re.compile(r"^Solution:\s+(\d+)\s+([\d.]+)")
RX_HEAD_ENGINE = re.compile(r"^NV:\s*(\d+)\s+TD:\s*([\d.]+)")
RX_ROW = re.compile(r"^\s*\d+\s+(-?[\d.]+)\s+(-?[\d.]+)")


def read_instance(path):
    """Returns (capacity, max_vehicles, {cust_no: (x, y, d, p, ready, due, service)}).

    Nodes are keyed by ROW POSITION (0..n, depot first), which is the numbering
    the engine assigns (Data.cpp reads WC rows with `id++`) and the one the
    published solutions use: the medium instances happen to print sequential
    CUST NOs, the small ones print sparse names (rcdp0501 rows are 0, 46, 56,
    ...) yet their reference routes say 1..n. The second return value reports
    the file's own CUST NO order so a mismatch is visible.
    """
    lines = Path(path).read_text(encoding="utf-8", errors="ignore").splitlines()
    capacity = max_vehicles = None
    for ln in lines:
        t = ln.split()
        if len(t) == 3 and all(x.lstrip("-").isdigit() for x in t):
            # the "nb_customers max_vehicles capacity" line (line 5)
            capacity = float(t[2])
            max_vehicles = int(t[1])
            break
    start = next(i for i, ln in enumerate(lines) if ln.strip().startswith("CUST NO.")) + 1
    nodes, file_ids = {}, []
    for ln in lines[start:]:
        if not ln.strip():
            continue
        t = ln.split()
        if len(t) < 8:
            continue
        file_ids.append(int(t[0]))
        nodes[len(nodes)] = tuple(float(v) for v in t[1:8])
    return capacity, max_vehicles, nodes, file_ids


def euclid(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def read_solution(path):
    """Accepts both the published format ("Solution: <V> <D>") and the engine's
    output ("NV: <V> TD: <D> TC: <T>" + "Route k: ..." lines)."""
    lines = Path(path).read_text(encoding="utf-8", errors="ignore").splitlines()
    m = RX_HEAD.match(lines[0].strip()) or RX_HEAD_ENGINE.match(lines[0].strip())
    if not m:
        raise SystemExit("cannot parse header of %s" % path)
    vehicles, cost = int(m.group(1)), float(m.group(2))
    routes = []
    for ln in lines[1:]:
        ln = re.sub(r"^\s*Route\s+\d+\s*:", "", ln.strip())
        ids = [int(t) for t in ln.replace(",", " ").split() if t.strip().lstrip("-").isdigit()]
        if not ids:
            continue
        # both formats open with the depot; the published one omits the closing
        # depot (the return leg is implied)
        if ids[0] != 0:
            ids = [0] + ids
        if ids[-1] != 0:
            ids = ids + [0]
        routes.append(ids)
    return vehicles, cost, routes


def verify(inst_path, sol_path, verbose=True):
    capacity, max_vehicles, nodes, file_ids = read_instance(inst_path)
    veh, cost, routes = read_solution(sol_path)
    customers = sorted(c for c in nodes if c != 0)
    n = len(customers)
    problems, notes = [], []
    if file_ids and file_ids != list(range(len(file_ids))):
        notes.append("instance prints sparse CUST NOs (%s...), solutions use 1..n"
                     % ",".join(str(x) for x in file_ids[:4]))
    seen = []
    total_distance = 0.0
    for ridx, route in enumerate(routes, 1):
        stops = [c for c in route if c != 0]
        seen.extend(stops)
        for c in stops:
            if c not in nodes:
                problems.append("route %d references unknown customer %d" % (ridx, c))
        if any(c not in nodes for c in stops):
            continue
        # load dynamics: leave with the route's total delivery
        load = sum(nodes[c][2] for c in stops)
        if load > capacity + 1e-9:
            problems.append("route %d preload %.1f > capacity %.1f" % (ridx, load, capacity))
        t = nodes[0][4] + nodes[0][6]
        prev = 0
        for c in stops:
            x, y, d, p, ready, due, service = nodes[c]
            t += euclid(nodes[prev], nodes[c])
            if t > due + 1e-9:
                problems.append("route %d customer %d: arrive %.2f > due %.2f" % (ridx, c, t, due))
            t = max(t, ready) + service
            load = load - d + p
            if load > capacity + 1e-9:
                problems.append("route %d customer %d: load %.1f > capacity %.1f" % (ridx, c, load, capacity))
            prev = c
        t += euclid(nodes[prev], nodes[0])
        total_distance += sum(euclid(nodes[a], nodes[b]) for a, b in
                              zip([0] + stops, stops + [0]))
        if t > nodes[0][5] + 1e-9:
            problems.append("route %d returns at %.2f > depot due %.2f" % (ridx, t, nodes[0][5]))
    missing = sorted(set(customers) - set(seen))
    dup = sorted({c for c in seen if seen.count(c) > 1})
    if missing:
        problems.append("unserved customers: %s" % missing[:12])
    if dup:
        problems.append("customers served twice: %s" % dup[:12])
    if len(routes) != veh:
        problems.append("header says %d routes, found %d" % (veh, len(routes)))
    if max_vehicles is not None and len(routes) > max_vehicles:
        problems.append("%d routes > instance VEHICLE NUMBER %d" % (len(routes), max_vehicles))
    if abs(total_distance - cost) > 0.05:
        problems.append("recomputed distance %.3f != header cost %.3f" % (total_distance, cost))
    if verbose:
        print("%-10s V %2d/%2d D %9.3f (header %9.3f, delta %+.3f) -> %s"
              % (Path(sol_path).stem, len(routes), veh, total_distance, cost,
                 total_distance - cost, "FEASIBLE" if not problems else "PROBLEM"))
        for note in notes:
            print("      . " + note)
        for p in problems:
            print("      ! " + p)
    return not problems, total_distance, cost


def main():
    if len(sys.argv) == 2 and sys.argv[1] == "--all":
        bad = 0
        for sol in sorted((ROOT / "solutions" / "WC").glob("*.txt")):
            inst = None
            for ds in ("WC_medium", "WC_small"):
                cand = ROOT / "instances" / ds / sol.name
                if cand.exists():
                    inst = cand
                    break
            if inst is None:
                print("%-10s no instance file (reference ships for an instance we do not have)" % sol.stem)
                continue
            ok, _, _ = verify(inst, sol)
            bad += 0 if ok else 1
        print("published solutions with problems: %d" % bad)
        return 0 if bad == 0 else 1
    ok, _, _ = verify(sys.argv[1], sys.argv[2])
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
