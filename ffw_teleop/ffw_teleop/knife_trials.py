"""Real-robot comparison of the knife policy against baselines: trial order, results, summary.

Conditions (knife_policy_real.sh: KNIFE_CONDITION=<name>):
  proposed  depth student trained with the arm lag (knife_tall_lag_handle3_depth_student)
  no_depth  same training without the depth images (knife_tall_lag_handle3_student)
  no_lag    student trained without the arm lag (knife_slice_student_it3000)
  fixed     fixed trajectory, no policy: straight press with the library grip (--fixed-action)

  python3 -m ffw_teleop.knife_trials plan --name cmp1 --trials 10 --food cucumber --thick-mm 15
  python3 -m ffw_teleop.knife_trials next --name cmp1
  python3 -m ffw_teleop.knife_trials record --name cmp1 --result success [--note "..."]
  python3 -m ffw_teleop.knife_trials summary --name cmp1

The order is randomised in rounds (every round runs each condition once, in random order, for
--block-size trials in a row) so that knife wear, food batch and drift fall on all conditions alike. `record` attaches the newest episode
log of the trial's condition (written after the trial started) and stores its automatic metrics.
Result labels: success = slice fully separated; partial = the blade entered but the slice is still
attached; fail = no cut, knife slipped / dropped, or the run stopped (the safety status is kept apart).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

CONDITIONS = ["proposed", "no_depth", "no_lag", "fixed"]
RESULTS = ["success", "partial", "fail"]
ROOT = Path.home() / ".local/state/ai_worker/knife_policy"
FIELDS = ["trial", "block", "condition", "food", "thick_mm", "started", "result", "note", "episode",
          "status", "duration_s", "max_depth_est_mm", "min_edge_over_board_mm", "max_drop_mm",
          "speed_clipped_ticks", "log_condition"]


def path_of(name):
  return ROOT / "trials" / f"{name}.csv"


def load(name):
  p = path_of(name)
  if not p.exists():
    sys.exit(f"no trial plan {p} (run: plan --name {name})")
  with p.open() as f:
    return list(csv.DictReader(f))


def save(name, rows):
  p = path_of(name)
  tmp = p.with_suffix(".tmp")
  with tmp.open("w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=FIELDS)
    w.writeheader()
    w.writerows(rows)
  tmp.replace(p)


def episode_metrics(path):
  z = np.load(path, allow_pickle=False)
  meta = json.loads(str(z["meta"]))
  t = z["t"]
  m = {"status": str(z["status"]), "duration_s": f"{float(t[-1]) if len(t) else 0.0:.2f}",
       "speed_clipped_ticks": meta.get("speed_clipped_ticks", ""), "log_condition": meta.get("condition", "")}
  if len(t):
    m["max_depth_est_mm"] = f"{float(np.max(z['depth_est'])) * 1000:.1f}"
    m["min_edge_over_board_mm"] = f"{float(np.min(z['edge_over_board'])) * 1000:.1f}"
    m["max_drop_mm"] = f"{float(np.max(z['drop'])) * 1000:.1f}"
  return m


def cmd_plan(a):
  p = path_of(a.name)
  if p.exists() and not a.force:
    sys.exit(f"{p} exists (--force to overwrite)")
  conds = a.conditions.split(",")
  bad = [c for c in conds if c not in CONDITIONS]
  if bad:
    sys.exit(f"unknown conditions {bad}; choose from {CONDITIONS}")
  rng = np.random.default_rng(a.seed)
  rows, n, left = [], 0, {c: a.trials for c in conds}
  b = 0
  while any(left.values()):  # rounds: every condition once, in random order, run-length block_size
    b += 1
    order = [c for c in rng.permutation(conds) if left[c]]
    for _ in range(100):  # no condition twice in a row across rounds
      if not rows or len(order) < 2 or order[0] != rows[-1]["condition"]:
        break
      order = list(rng.permutation(order))
    for c in order:
      for _ in range(min(a.block_size, left[c])):
        n += 1
        left[c] -= 1
        rows.append({k: "" for k in FIELDS} | {"trial": n, "block": b, "condition": str(c), "food": a.food,
                                                "thick_mm": a.thick_mm})
  p.parent.mkdir(parents=True, exist_ok=True)
  save(a.name, rows)
  (p.with_suffix(".json")).write_text(json.dumps(vars(a) | {"created": time.strftime("%F %T")}, indent=1))
  print(f"{p}: {len(rows)} trials ({a.trials} per condition, {a.block_size} in a row, rounds randomised, seed {a.seed})")
  print("order:", " ".join(r["condition"] for r in rows))


def current(rows):
  for r in rows:
    if not r["result"]:
      return r
  return None


def cmd_next(a):
  rows = load(a.name)
  r = current(rows)
  if r is None:
    print("all trials recorded")
    return
  if not r["started"]:
    r["started"] = time.strftime("%F %T")
    save(a.name, rows)
  done = sum(1 for x in rows if x["result"])
  prev = next((x for x in reversed(rows) if x["result"]), None)
  print(f"trial {r['trial']}/{len(rows)} (block {r['block']}): condition {r['condition']}, "
        f"food {r['food']}, thickness {r['thick_mm']} mm  [{done} recorded]")
  if prev is None or prev["condition"] != r["condition"]:
    print(f"  restart the runner:  KNIFE_CONDITION={r['condition']} ./knife_policy_real.sh <same options as the "
          f"other conditions>")
  else:
    print("  same condition as the last trial: no restart needed")


def cmd_record(a):
  rows = load(a.name)
  r = current(rows) if a.trial is None else next(x for x in rows if int(x["trial"]) == a.trial)
  if r is None:
    sys.exit("all trials recorded (use --trial N to overwrite one)")
  ep = None
  if a.episode == "none":
    ep = None
  elif a.episode:
    ep = Path(a.episode).expanduser()
  else:  # newest log of this condition written after the trial started
    t0 = time.mktime(time.strptime(r["started"], "%Y-%m-%d %H:%M:%S")) if r["started"] else 0.0
    for p in sorted(ROOT.glob("episode_*.npz"), key=lambda p: p.stat().st_mtime, reverse=True):
      if p.stat().st_mtime < t0 - 1:
        break
      if json.loads(str(np.load(p)["meta"])).get("condition") == r["condition"]:
        ep = p
        break
    if ep is None:
      print(f"WARNING: no episode log of condition {r['condition']} since {r['started'] or 'ever'}; "
            "recording the result without metrics (--episode PATH to attach one)")
  r.update(result=a.result, note=a.note or "", episode=str(ep or ""))
  if ep is not None:
    r.update(episode_metrics(ep))
    if r["log_condition"] != r["condition"]:
      print(f"WARNING: the log says condition '{r['log_condition']}', the plan '{r['condition']}'")
  save(a.name, rows)
  print(f"trial {r['trial']} {r['condition']}: {a.result}  status {r.get('status', '')}, "
        f"depth est {r.get('max_depth_est_mm', '')} mm, {Path(r['episode']).name if r['episode'] else 'no log'}")
  cmd_next(a)


def wilson(k, n, z=1.96):
  if n == 0:
    return (float("nan"), float("nan"))
  p = k / n
  d = 1 + z * z / n
  c = (p + z * z / (2 * n)) / d
  h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
  return max(0.0, c - h), min(1.0, c + h)


def fisher_two_sided(a, b, c, d):
  """2x2 table [[a, b], [c, d]] (successes / failures of two conditions): two-sided exact p."""
  n1, n2, k = a + b, c + d, a + c
  def pr(x):
    return math.comb(n1, x) * math.comb(n2, k - x) / math.comb(n1 + n2, k)
  p0 = pr(a)
  lo, hi = max(0, k - n2), min(k, n1)
  return min(1.0, sum(pr(x) for x in range(lo, hi + 1) if pr(x) <= p0 * (1 + 1e-9)))


def cmd_summary(a):
  rows = [r for r in load(a.name) if r["result"]]
  conds = [c for c in CONDITIONS if any(r["condition"] == c for r in rows)]
  kr = sum(r["result"] == "success" for r in rows if r["condition"] == a.ref)
  nr = sum(r["condition"] == a.ref for r in rows)
  print(f"{'condition':10s} {'n':>3s} {'success':>8s} {'partial':>8s} {'fail':>5s} {'rate':>6s} {'95% CI':>13s} "
        f"{'stopped':>8s} {'depth mm':>9s} {'p vs ' + a.ref:>12s}")
  for c in conds:
    rs = [r for r in rows if r["condition"] == c]
    n = len(rs)
    k = sum(r["result"] == "success" for r in rs)
    part = sum(r["result"] == "partial" for r in rs)
    stop = sum(r.get("status", "").startswith("stopped") for r in rs)
    dep = [float(r["max_depth_est_mm"]) for r in rs if r.get("max_depth_est_mm")]
    lo, hi = wilson(k, n)
    print(f"{c:10s} {n:3d} {k:8d} {part:8d} {n - k - part:5d} {k / n:6.0%} {f'[{lo:.0%}, {hi:.0%}]':>13s} "
          f"{stop:8d} {(f'{np.median(dep):.0f}' if dep else '-'):>9s}", end="")
    if c != a.ref and nr:
      print(f" {fisher_two_sided(kr, nr - kr, k, n - k):12.3f}")
    else:
      print(f" {'-':>12s}")
  print("rate = full separation; CI = Wilson 95%; p = two-sided Fisher exact test of the success rate vs "
        f"{a.ref}; depth mm = median of the estimated max edge depth below the food top")


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  sub = ap.add_subparsers(dest="cmd", required=True)
  p = sub.add_parser("plan", help="make a block-randomised trial order")
  p.add_argument("--name", required=True)
  p.add_argument("--trials", type=int, default=10, help="trials per condition")
  p.add_argument("--conditions", default=",".join(CONDITIONS))
  p.add_argument("--food", default="", help="food label (same food for every condition)")
  p.add_argument("--thick-mm", type=float, default=15.0)
  p.add_argument("--block-size", type=int, default=1,
                  help="trials of one condition in a row (fewer runner restarts; 1 = fully interleaved)")
  p.add_argument("--seed", type=int, default=0)
  p.add_argument("--force", action="store_true")
  p = sub.add_parser("next", help="show (and start the clock of) the next trial")
  p.add_argument("--name", required=True)
  p = sub.add_parser("record", help="record the result of the current trial")
  p.add_argument("--name", required=True)
  p.add_argument("--result", required=True, choices=RESULTS)
  p.add_argument("--note", default="")
  p.add_argument("--trial", type=int, default=None, help="overwrite this trial instead of the current one")
  p.add_argument("--episode", default="", help="episode log to attach (default: newest of the condition; 'none')")
  p = sub.add_parser("summary", help="success rates per condition")
  p.add_argument("--name", required=True)
  p.add_argument("--ref", default="proposed")
  a = ap.parse_args()
  {"plan": cmd_plan, "next": cmd_next, "record": cmd_record, "summary": cmd_summary}[a.cmd](a)


if __name__ == "__main__":
  main()
