"""Independent feasibility verifier for JD VRPSPDTW solutions.

Re-derives everything from the instance file (explicit distance/time matrices,
per-customer delivery/pickup, time windows, capacity) -- no solver code involved.

Checks per route:
  1. load dynamics: start = sum(deliveries); load <- load - delivery + pickup
     at every customer; load <= CAPACITY at every point (start incl.)
  2. time windows: departure at depot ready time plus service, arrival = prev departure + travel;
     service start = max(arrival, ready) <= due; depot return <= depot due
  3. all customers 1..n served exactly once
  4. distance recomputed from the matrix (x unit_cost) matches the header TD,
     and TC = TD + DISPATCH x NV (report-only for published reference headers)

Supports both file formats:
  engine : "NV: V TD: .. TC: .." + "Route k: a b c"
  published: "Solution: V total" + "0, a, b, ..." lines

Usage: python verify_jd_solution.py <instance.txt> <solution.txt> [--dispatch_override COST]
Exit 0 = feasible, 1 = any violation.
"""
import argparse
import math
import re


def parse_instance(path):
    txt = open(path, encoding="utf-8", errors="replace").read()
    hdr = dict(re.findall(r"^(\w+)\s*:\s*([^\n]+)", txt, re.M))
    n = int(hdr["DIMENSION"]) - 1
    cap = float(hdr["CAPACITY"])
    dispatch = float(hdr["DISPATCHINGCOST"])
    unit = float(hdr["UNITCOST"])
    if not all(math.isfinite(cost) and cost >= 0 for cost in (dispatch, unit)):
        raise ValueError("JD dispatch and unit costs must be finite and nonnegative")
    nodes = {}
    in_nodes = in_dt = False
    dist, time = {}, {}
    for line in txt.splitlines():
        s = line.strip()
        if s.startswith("NODE_SECTION"):
            in_nodes, in_dt = True, False
            continue
        if s.startswith("DISTANCETIME_SECTION"):
            in_nodes, in_dt = False, True
            continue
        if in_nodes and s:
            t = s.split(",")
            if len(t) >= 6:
                i = int(t[0])
                nodes[i] = tuple(float(x) for x in t[1:6])  # d, p, ready, due, service
                if len(nodes) == n + 1:
                    in_nodes = False
        elif in_dt and s:
            t = s.split(",")
            if len(t) >= 4:
                i, j = int(t[0]), int(t[1])
                dist[(i, j)] = float(t[2]) * unit
                time[(i, j)] = float(t[3])
                if len(dist) == (n + 1) * (n + 1) - (n + 1):
                    in_dt = False
    assert len(nodes) == n + 1 and len(dist) == (n + 1) * (n + 1) - (n + 1), \
        f"parse failed: nodes={len(nodes)} dist={len(dist)}"
    return {"n": n, "cap": cap, "dispatch": dispatch, "unit": unit,
            "nodes": nodes, "dist": dist, "time": time}


def parse_solution(path):
    txt = open(path, encoding="utf-8", errors="replace").read().strip()
    lines = [l.strip() for l in txt.splitlines() if l.strip()]
    if lines[0].startswith("NV:"):
        m = re.fullmatch(r"NV:\s*(\d+)\s+TD:\s*(\S+)\s+TC:\s*(\S+)", lines[0])
        if not m:
            raise ValueError("Malformed engine solution header")
        nv, td, tc = int(m.group(1)), float(m.group(2)), float(m.group(3))
        if not all(math.isfinite(cost) and cost >= 0 for cost in (td, tc)):
            raise ValueError("Engine TD and TC must be finite and nonnegative")
        routes = [[int(x) for x in l.split(":")[1].split()] for l in lines[1:]
                  if l.startswith("Route")]
        return {"fmt": "engine", "nv": nv, "td": td, "tc": tc, "total": tc, "routes": routes}
    m = re.match(r"Solution:\s*(\d+)\s+([\d.]+)", lines[0])
    nv, total = int(m.group(1)), float(m.group(2))
    routes = []
    for l in lines[1:]:
        # OURS store format keeps the engine "Route k:" prefix; the published
        # format has bare/comma lines. Without stripping, the route index k is
        # picked up as a customer (bug found 2026-10-06 re-verifying OURS).
        l = re.sub(r"^\s*Route\s+\d+\s*:", "", l)
        seq = [int(x) for x in re.findall(r"-?\d+", l)]
        if seq and seq[0] == 0:
            seq = seq[1:]
        if seq and seq[-1] == 0:
            seq = seq[:-1]
        if seq:
            routes.append(seq)
    return {"fmt": "published", "nv": nv, "td": None, "tc": None,
            "total": total, "routes": routes}


def verify(inst, sol, eps=1e-6):
    n, cap = inst["n"], inst["cap"]
    nodes, dist, tm = inst["nodes"], inst["dist"], inst["time"]
    depot_due = nodes[0][3]
    problems, notes = [], []

    served = [c for r in sol["routes"] for c in r]
    if sorted(served) != list(range(1, n + 1)):
        dup = sorted({c for c in served if served.count(c) > 1})
        missing = sorted(set(range(1, n + 1)) - set(served))
        problems.append(f"coverage: dup={dup[:5]} missing={missing[:5]}")
    if len(sol["routes"]) != sol["nv"]:
        problems.append(f"route count {len(sol['routes'])} != NV {sol['nv']}")

    total_dist = 0.0
    for k, route in enumerate(sol["routes"], 1):
        # capacity with load dynamics
        load = sum(nodes[c][0] for c in route)
        if load > cap + eps:
            problems.append(f"route {k}: initial load {load:.6f} > cap {cap}")
        for c in route:
            load = load - nodes[c][0] + nodes[c][1]
            if load > cap + eps:
                problems.append(f"route {k}: load {load:.6f} > cap {cap} at cust {c}")
        # time windows
        t = nodes[0][2] + nodes[0][4]
        prev = 0
        for c in route:
            t += tm[(prev, c)]
            start = max(t, nodes[c][2])
            if start > nodes[c][3] + eps:
                problems.append(f"route {k}: arrival {t:.3f} (start {start:.3f}) "
                                f"> due {nodes[c][3]:.0f} at cust {c}")
            t = start + nodes[c][4]
            total_dist += dist[(prev, c)]
            prev = c
        total_dist += dist[(prev, 0)]
        t += tm[(prev, 0)]
        if t > depot_due + eps:
            problems.append(f"route {k}: depot return {t:.3f} > depot due {depot_due:.0f}")

    if sol["td"] is not None and abs(total_dist - sol["td"]) > 0.6:  # header TD is integer-rounded
        problems.append(f"distance mismatch: recomputed {total_dist:.4f} vs header TD {sol['td']}")
    tc = total_dist + inst["dispatch"] * sol["nv"]
    if sol["fmt"] == "engine":
        if not math.isclose(tc, sol["tc"], rel_tol=1e-12, abs_tol=1e-6):
            problems.append(f"total mismatch: recomputed {tc:.4f} vs header TC {sol['tc']}")
    elif abs(tc - sol["total"]) > 0.05:
        if abs(sol["total"] - total_dist) <= 0.05:
            # OURS store format keeps "Solution: <M> <D>" (D, not total)
            notes.append(f"header is D {sol['total']} (OURS store format); "
                         f"recomputed TD={total_dist:.4f} TC={tc:.4f}")
        else:
            notes.append(f"header total {sol['total']} vs recomputed {tc:.4f}")
    return problems, notes, total_dist


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Independently verify a JD solution")
    parser.add_argument("instance")
    parser.add_argument("solution")
    parser.add_argument("--dispatch_override", type=float,
                        help="dispatch cost override used when solving the instance")
    args = parser.parse_args()
    inst = parse_instance(args.instance)
    if args.dispatch_override is not None:
        if not math.isfinite(args.dispatch_override) or args.dispatch_override < 0:
            parser.error("--dispatch_override must be finite and nonnegative")
        inst["dispatch"] = args.dispatch_override
    sol = parse_solution(args.solution)
    problems, notes, td = verify(inst, sol)
    status = "FEASIBLE" if not problems else "INFEASIBLE"
    print(f"{status}: {args.solution}  (NV={sol['nv']}, recomputed TD={td:.4f}, "
          f"recomputed TC={td + inst['dispatch'] * sol['nv']:.4f}, header total={sol['total']})")
    for p in problems[:10]:
        print("  VIOLATION:", p)
    for nt in notes:
        print("  note:", nt)
    raise SystemExit(0 if not problems else 1)
