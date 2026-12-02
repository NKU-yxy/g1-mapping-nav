#!/usr/bin/env python3
"""Summarize one AUTO_NAV test from the bridge log and the author log.

  python3 nav_test_report.py --bridge ~/wk_hiking_bridge_logs/bridge_*.jsonl \
                             --author <session>/author.stdout.log [--out report.json]

Either input may be omitted. Only reads files.
"""
import argparse
import collections
import glob
import json
import math
import os


def read_jsonl(path):
    rows = []
    with open(path, errors="replace") as handle:
        for line in handle:
            try:
                rows.append(json.loads(line))
            except ValueError:
                pass
    return rows


def author_lines(path):
    files = sorted(glob.glob(path + "*")) if not os.path.isfile(path) else [path]
    for name in files:
        with open(name, errors="replace") as handle:
            for line in handle:
                for prefix in ("AUTHOR_COMMAND ", "AUTO_PHASE ", "AUTHOR_NAV_INPUT "):
                    if line.startswith(prefix):
                        try:
                            yield prefix.strip(), json.loads(line[len(prefix):])
                        except ValueError:
                            pass


def bridge_summary(rows):
    ticks = [r for r in rows if "seq" in r]
    if not ticks:
        return {"ticks": 0}
    whys = collections.Counter(r["why"] for r in ticks)
    unhealthy = collections.Counter(r["why"] for r in ticks if not r["health"])
    gaps = [b["t"] - a["t"] for a, b in zip(ticks, ticks[1:])]
    goals = [r for r in rows if r.get("event") == "goal"]
    out = {"ticks": len(ticks), "duration_s": round(ticks[-1]["t"] - ticks[0]["t"], 2),
           "sent": sum(1 for r in ticks if r["sent"]),
           "start": next((r for r in rows if r.get("event") == "start"), None),
           "why": dict(whys.most_common()), "unhealthy": dict(unhealthy.most_common()),
           "max_tick_gap_ms": round(1000 * max(gaps), 1) if gaps else None,
           "ticks_over_100ms": sum(1 for g in gaps if g > 0.1),
           "pose_jumps": ticks[-1].get("jumps"), "turns": ticks[-1].get("turns"),
           "straights": ticks[-1].get("straights"), "goals": [g["goal"] for g in goals],
           "nearest_obstacle_min_m": min((r["nearest_m"] for r in ticks if r.get("nearest_m")), default=None)}
    navs = [r.get("nav") or {} for r in ticks]
    icps = [r.get("icp") for r in ticks if r.get("icp")]
    offsets = [r["clock_offset_s"] for r in ticks if r.get("clock_offset_s") is not None]
    out.update({
        "routes": [r.get("route") for r in rows if r.get("event") == "route"],
        "refused_goals": [g.get("refused") for g in goals if g.get("refused")],
        "stair_crossings": max((n.get("crossings") or 0 for n in navs), default=0),
        "detours": max((n.get("detours") or 0 for n in navs), default=0),
        "max_dev_m": max((n.get("dev_m") or 0.0 for n in navs), default=0.0),
        "longest_blocked_s": max((n.get("blocked_s") or 0.0 for n in navs), default=0.0),
        "passage_holds": sorted({r["why"] for r in ticks if r["why"] in
                                 ("passage_drift", "passage_timeout", "passage_entry_misaligned")}),
        "icp_max_fails_in_row": max((i.get("fails_in_row", 0) for i in icps), default=None),
        "icp_max_corr_m": max((i.get("corr_m", 0.0) for i in icps), default=None),
        "clock_offset_s": None if not offsets else {"min": round(min(offsets), 3), "max": round(max(offsets), 3)},
        "offers": dict(collections.Counter(r.get("offer") for r in ticks if r.get("offer")))})
    arrived = [r for r in ticks if r["why"] == "arrived" and r.get("pose") and r.get("goal")]
    if arrived:
        r = arrived[0]
        (x, y, yaw), (gx, gy, gyaw) = r["pose"], r["goal"]
        out["arrival"] = {"t_from_start_s": round(r["t"] - ticks[0]["t"], 2),
                          "pos_err_m": round(math.hypot(x - gx, y - gy), 3),
                          "yaw_err_deg": None if gyaw is None else round(math.degrees(
                              math.atan2(math.sin(yaw - gyaw), math.cos(yaw - gyaw))), 1),
                          "note": "localization estimate, not ground truth: measure with tape"}
    return out


def author_summary(path):
    phases, exits, commands = [], collections.Counter(), []
    config = None
    for kind, data in author_lines(path):
        if kind == "AUTHOR_NAV_INPUT":
            config = data
        elif kind == "AUTO_PHASE":
            phases.append((data.get("t"), data.get("phase")))
            reason = data.get("nav_reason")
            if reason and reason.startswith("auto_nav_"):
                exits[reason] += 1
        elif kind == "AUTHOR_COMMAND":
            commands.append(data)
    auto = [c for c in commands if c.get("phase") == "AUTO_NAV"]
    out = {"nav_input": config, "phase_changes": len(phases), "auto_nav_events": dict(exits),
           "commands": len(commands), "auto_nav_ticks": len(auto)}
    if auto:
        reasons = collections.Counter((c.get("nav") or {}).get("reason") for c in auto)
        moving = [c for c in auto if any(abs(v) > 0 for v in c["base_velocity_cmd"])]
        ages = [(c.get("nav") or {}).get("age_ms") for c in auto]
        ages = [a for a in ages if a is not None]
        stale_run = best = 0
        for c in auto:
            stale_run = 0 if (c.get("nav") or {}).get("ok") else stale_run + 1
            best = max(best, stale_run)
        out.update({"auto_nav_s": round(len(auto) * 0.02, 2), "moving_ticks": len(moving),
                    "nav_reason": dict(reasons.most_common()),
                    "nav_age_ms_median": sorted(ages)[len(ages) // 2] if ages else None,
                    "nav_age_ms_max": max(ages) if ages else None,
                    "longest_zero_run_s": round(best * 0.02, 2),
                    "combined_vx_wz_ticks": sum(1 for c in auto if c["base_velocity_cmd"][0] and c["base_velocity_cmd"][2]),
                    "max_casing_C": max((c.get("thermal") or {}).get("max_casing_C", 0) for c in auto)})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bridge")
    ap.add_argument("--author")
    ap.add_argument("--out")
    args = ap.parse_args()
    report = {}
    if args.bridge:
        report["bridge"] = bridge_summary(read_jsonl(args.bridge))
    if args.author:
        report["author"] = author_summary(args.author)
    text = json.dumps(report, indent=2, ensure_ascii=False, default=str)
    if args.out:
        with open(args.out, "w") as handle:
            handle.write(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
