"""Lab 34.1: seven planners, one map.

RD-2 must fly 30 m above a village from its launch point to a solar plant, around two
exclusion zones, a telecom tower, a kiln chimney and a U of tall residential towers
(plan2d.world()). The lab runs every planner of Section 34.3 on the same map and
records, for each, the path length, the smallest clearance to a true obstacle, the
work done and the time taken:

    Dijkstra and A* on a 2 m grid, A* with an inflated heuristic (weight 2),
    A* followed by line-of-sight shortcutting, the visibility graph (exact),
    RRT (20 seeds) and RRT* (5 seeds, 4,000 samples each),
    a potential field from the start (trapped in the U) and from a second start,
    tabular Q-learning on a 10 m grid (episodes until it matches A*), started
    pessimistic and, for contrast, optimistic.

    tools/sitl/venv/bin/python labs/ch34/planners_lab.py        # about 1 minute
Writes results/planners.json and results/planners.npz
(paths and trees for Figures 34.5 and 34.9).
"""
import json
import math
import os
import time
from pathlib import Path

import numpy as np

import plan2d as P

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
START2 = (400.0, 20.0)       # a second launch point, south


def summary(name, r, m):
    out = dict(planner=name, length_m=round(r["length"], 1), work=int(r["work"]),
               ms=round(r["ms"], 1))
    if r.get("path") is not None and np.isfinite(r["length"]):
        out["clearance_m"] = round(m.clearance(r["path"]), 2)
        out["waypoints"] = int(len(r["path"]))
    return out


def main():
    os.nice(5)
    t_all = time.time()
    m = P.Map()
    res, arrays = {}, {}
    straight = math.dist(P.START, P.GOAL)
    res["map"] = dict(size_m=[P.W, P.H], cell_m=P.CELL, r_safe_m=P.R_SAFE,
                      start=P.START, goal=P.GOAL, straight_m=round(straight, 1),
                      cells=m.nx * m.ny, blocked_cells=int(m.occ.sum()),
                      blocked_share=round(float(m.occ.mean()), 3),
                      obstacles={k: round(v.area) for k, v in m.obs.items()})

    rows = []
    d = P.dijkstra(m)
    a = P.astar(m)
    a2 = P.astar(m, weight=2.0)
    s = P.shortcut(m, a["path"])
    s["work"] = a["work"]
    s["ms"] += a["ms"]
    v = P.visgraph(m)
    for name, r in (("Dijkstra", d), ("A*", a), ("A*, weight 2", a2),
                    ("A* + shortcut", s), ("visibility graph", v)):
        rows.append(summary(name, r, m))
        arrays[name] = r["path"]
    res["visgraph"] = dict(nodes=v["nodes"], edges=v["edges"], pair_tests=v["work"])
    arrays["closed_dijkstra"] = np.array(sorted(d["closed"]), dtype=np.int16)
    arrays["closed_astar"] = np.array(sorted(a["closed"]), dtype=np.int16)

    rr = [P.rrt(m, seed=k) for k in range(20)]
    ok = [r for r in rr if r["path"] is not None]
    L = np.array([r["length"] for r in ok])
    res["rrt"] = dict(found=len(ok), of=len(rr), median_m=round(float(np.median(L)), 1),
                      min_m=round(float(L.min()), 1), max_m=round(float(L.max()), 1),
                      median_samples=int(np.median([r["work"] for r in ok])),
                      median_ms=round(float(np.median([r["ms"] for r in ok])), 1))
    best = min(ok, key=lambda r: abs(r["length"] - np.median(L)))
    rows.append(summary("RRT (median of 20)", best, m))
    arrays["RRT"] = best["path"]
    arrays["rrt_tree_pts"], arrays["rrt_tree_par"] = best["tree"]
    sm = [P.shortcut(m, r["path"])["length"] for r in ok]
    res["rrt"]["shortcut_median_m"] = round(float(np.median(sm)), 1)

    rs = [P.rrt_star(m, seed=k) for k in range(5)]
    oks = [r for r in rs if r["path"] is not None]
    Ls = np.array([r["length"] for r in oks])
    res["rrt_star"] = dict(found=len(oks), of=len(rs), samples=4000,
                           median_m=round(float(np.median(Ls)), 1),
                           min_m=round(float(Ls.min()), 1), max_m=round(float(Ls.max()), 1),
                           first_found_median=int(np.median([r["first"] for r in oks])),
                           median_ms=round(float(np.median([r["ms"] for r in oks])), 1))
    bs = min(oks, key=lambda r: abs(r["length"] - np.median(Ls)))
    rows.append(summary("RRT* (median of 5)", bs, m))
    arrays["RRT*"] = bs["path"]

    p1 = P.potential(m)
    p2 = P.potential(m, start=START2)
    res["potential"] = dict(from_start=dict(reached=p1["reached"],
                                            stuck_at=p1.get("stuck_at"),
                                            steps=p1["work"]),
                            from_start2=dict(start=START2, reached=p2["reached"],
                                             length_m=round(p2["length"], 1),
                                             steps=p2["work"]))
    if p2["reached"]:
        res["potential"]["from_start2"]["clearance_m"] = round(m.clearance(p2["path"]), 2)
        a_2 = P.astar(m, start=START2)
        res["potential"]["from_start2"]["astar_shortcut_m"] = round(
            P.shortcut(m, a_2["path"])["length"], 1)
    arrays["potential"] = p1["path"]
    arrays["potential2"] = p2["path"]

    q = P.qlearn(m)
    res["qlearning"] = dict(cell_m=10.0, states=q["cells"], astar_coarse_m=round(q["ref"], 1),
                            hit=q["hit"], total_steps=q["work"], ms=round(q["ms"]))
    arrays["q_curve"] = q["curve"]
    qo = P.qlearn(m, episodes=1500, q0=0.0)            # the optimistic start, for contrast
    res["qlearning_optimistic"] = dict(episodes=1500, hit=qo["hit"], total_steps=qo["work"],
                                       greedy_found_goal=bool(np.isfinite(
                                           qo["curve"][:, 2]).any()))
    res["qlearning"]["astar_coarse_expanded"] = int(P.astar(P.Map(m.r, 10.0, m.obs))["work"])

    res["table"] = rows
    res["seconds"] = round(time.time() - t_all, 1)
    (OUT / "planners.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "planners.npz", occ=m.occ, dist=m.dist.astype(np.float32),
                        **{k.replace(" ", "_").replace("*", "star").replace(",", ""): v
                           for k, v in arrays.items()})
    for r in rows:
        print(r)
    print({k: res[k] for k in ("rrt", "rrt_star", "potential", "qlearning", "visgraph")})
    print("seconds", res["seconds"])


if __name__ == "__main__":
    main()
