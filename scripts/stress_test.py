#!/usr/bin/env python3
"""Long-run acceptance check against the RUNNING system (reads the dashboard API, changes nothing by default).

    ./run_warehouse.sh --headless --no-camera                  # in one terminal
    python3 scripts/stress_test.py --minutes 30 --rate 2 --report docs/stress_report.md

Every number is measured from /api/state.  A target that could not be measured is reported as NOT MEASURED and
counts as a failure: missing evidence never passes.  Exit code 0 = every target met.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set

PASS, FAIL, NOT_MEASURED = "PASS", "FAIL", "NOT MEASURED"
MIN_RECHARGE_RISE = 5.0       # percent of battery gained for a charging episode to count


@dataclass(frozen=True)
class Targets:
    min_pick_success: float = 0.95
    min_delivery_success: float = 0.95
    max_near_misses_per_10min: float = 1.0
    min_orders_per_minute: float = 0.5
    min_workload_balance: float = 0.5      # least busy robot / busiest robot


@dataclass
class Check:
    name: str
    result: str
    detail: str


@dataclass
class Collector:
    first_sim_time: Optional[float] = None
    last_sim_time: float = 0.0
    metrics: dict = field(default_factory=dict)
    picks_ok: int = 0
    recharges: int = 0
    completed_at_first_recharge: Optional[int] = None
    collision_kinds: Dict[str, int] = field(default_factory=dict)
    events_missed: int = 0
    _prev_state: Dict[str, str] = field(default_factory=dict)
    _charge_start: Dict[str, float] = field(default_factory=dict)
    _seen_seq: Set[int] = field(default_factory=set)
    _last_seq: int = 0

    def feed(self, state: dict) -> None:
        sim_time = float(state.get("sim", {}).get("sim_time", 0.0))
        if self.first_sim_time is None:
            self.first_sim_time = sim_time
        self.last_sim_time = sim_time
        self.metrics = state.get("metrics") or self.metrics
        for robot in state.get("robots", []):
            self._feed_robot(robot)
        for event in state.get("events", []):
            self._feed_event(event)

    def _feed_robot(self, robot: dict) -> None:
        rid, now = robot.get("id", ""), robot.get("state", "")
        if self._prev_state.get(rid) == "PICKING" and now == "NAVIGATING_TO_PACKING":
            self.picks_ok += 1
        self._prev_state[rid] = now
        battery = float(robot.get("battery", 0.0))
        if "CHARG" in now or robot.get("charging"):
            self._charge_start.setdefault(rid, battery)
        elif rid in self._charge_start:
            if battery - self._charge_start.pop(rid) >= MIN_RECHARGE_RISE:
                self.recharges += 1
                if self.completed_at_first_recharge is None:
                    self.completed_at_first_recharge = int(self.metrics.get("completed", 0))

    def _feed_event(self, event: dict) -> None:
        seq = int(event.get("seq", 0))
        if seq in self._seen_seq:
            return
        self._seen_seq.add(seq)
        if self._last_seq and seq > self._last_seq + 1:
            self.events_missed += seq - self._last_seq - 1
        self._last_seq = max(self._last_seq, seq)
        if event.get("category") == "collision":
            kind = collision_kind(event.get("detail", ""))
            self.collision_kinds[kind] = self.collision_kinds.get(kind, 0) + 1

    @property
    def sim_minutes(self) -> float:
        return max(0.0, self.last_sim_time - (self.first_sim_time or 0.0)) / 60.0


def collision_kind(detail: str) -> str:
    text = detail.lower()
    if re.search(r"worker|human", text):
        return "human"
    if "forklift" in text:
        return "forklift"
    if re.search(r"with robot\b|'robot\d", text):
        return "robot"
    return "static"


def _ratio_check(name: str, ok: int, bad: int, minimum: float) -> Check:
    total = ok + bad
    if total == 0:
        return Check(name, NOT_MEASURED, "no attempts observed")
    rate = ok / total
    return Check(name, PASS if rate >= minimum else FAIL, f"{ok}/{total} = {rate:.1%} (target >= {minimum:.0%})")


def _zero_check(name: str, count: int, measured: bool) -> Check:
    if not measured:
        return Check(name, NOT_MEASURED, "no metrics received")
    return Check(name, PASS if count == 0 else FAIL, f"{count} (target 0)")


def evaluate(c: Collector, t: Targets = Targets()) -> List[Check]:
    m = c.metrics
    measured = bool(m)
    completed = int(m.get("completed", 0))
    collisions = int(m.get("collisions", 0))
    checks = [
        _zero_check("robot-robot collisions", c.collision_kinds.get("robot", 0), measured),
        _zero_check("robot-human collisions", c.collision_kinds.get("human", 0), measured),
        _zero_check("robot-forklift collisions", c.collision_kinds.get("forklift", 0), measured),
        _zero_check("all collisions (KPI)", collisions, measured),
    ]
    if c.events_missed:
        checks.append(Check("event feed complete", FAIL, f"{c.events_missed} events were missed between polls, "
                            "so the collision split above may be incomplete"))
    if c.sim_minutes <= 0 or not measured:
        checks.append(Check("near misses", NOT_MEASURED, "no simulated time observed"))
        checks.append(Check("orders per minute", NOT_MEASURED, "no simulated time observed"))
    else:
        per_10 = int(m.get("near_misses", 0)) / c.sim_minutes * 10.0
        checks.append(Check("near misses", PASS if per_10 <= t.max_near_misses_per_10min else FAIL,
                            f"{per_10:.2f} per 10 min (target <= {t.max_near_misses_per_10min})"))
        rate = completed / c.sim_minutes
        checks.append(Check("orders per minute", PASS if rate >= t.min_orders_per_minute else FAIL,
                            f"{rate:.2f} over {c.sim_minutes:.1f} simulated min (target >= {t.min_orders_per_minute})"))
    checks.append(_ratio_check("pick success", c.picks_ok, int(m.get("pickup_failures", 0)), t.min_pick_success))
    checks.append(_ratio_check("delivery success", completed, int(m.get("delivery_failures", 0)),
                               t.min_delivery_success))
    checks.append(Check("robots recharge", PASS if c.recharges else NOT_MEASURED,
                        f"{c.recharges} charging episodes gained >= {MIN_RECHARGE_RISE:.0f}%"))
    if c.completed_at_first_recharge is None:
        checks.append(Check("orders continue after charging", NOT_MEASURED, "no charging episode finished"))
    else:
        after = completed - c.completed_at_first_recharge
        checks.append(Check("orders continue after charging", PASS if after > 0 else FAIL,
                            f"{after} orders completed after the first recharge"))
    tasks = [int(v) for v in m.get("tasks_completed", [])]
    if not tasks or max(tasks) == 0:
        checks.append(Check("workload shared", NOT_MEASURED, "no completed tasks"))
    else:
        balance = min(tasks) / max(tasks)
        checks.append(Check("workload shared", PASS if balance >= t.min_workload_balance else FAIL,
                            f"tasks per robot {tasks}, balance {balance:.2f} (target >= {t.min_workload_balance})"))
    return checks


def format_report(c: Collector, checks: List[Check]) -> str:
    lines = [f"# Stress test ({time.strftime('%Y-%m-%d %H:%M')}, {c.sim_minutes:.1f} simulated minutes)", "",
             "| Result | Target | Measured |", "|---|---|---|"]
    lines += [f"| {x.result} | {x.name} | {x.detail} |" for x in checks]
    verdict = "ALL TARGETS MET" if all(x.result == PASS for x in checks) else "TARGETS NOT MET"
    return "\n".join(lines + ["", f"**{verdict}**", ""])


def get_json(url: str) -> dict:
    with urllib.request.urlopen(url, timeout=5) as r:             # noqa: S310 (operator-supplied local URL)
        return json.loads(r.read().decode())


def set_rate(base: str, rate: float) -> None:
    req = urllib.request.Request(f"{base}/api/orders/rate", method="POST",
                                 data=json.dumps({"orders_per_minute": rate}).encode(),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=10):                 # noqa: S310 (operator-supplied local URL)
        pass


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="http://localhost:3000")
    ap.add_argument("--minutes", type=float, default=30.0, help="simulated minutes to observe")
    ap.add_argument("--wall-limit", type=float, default=0.0, help="stop after this many wall minutes (default 8x --minutes)")
    ap.add_argument("--rate", type=float, default=None, help="set the order arrival rate before starting")
    ap.add_argument("--report", default="", help="write a markdown report to this file")
    args = ap.parse_args(argv)
    base = args.url.rstrip("/")
    if args.rate is not None:
        set_rate(base, args.rate)
    collector = Collector()
    wall_limit = (args.wall_limit or args.minutes * 8.0) * 60.0
    t_start = time.time()
    while collector.sim_minutes < args.minutes and time.time() - t_start < wall_limit:
        try:
            collector.feed(get_json(f"{base}/api/state"))
        except (urllib.error.URLError, TimeoutError, ValueError) as e:
            print(f"warning: could not read the dashboard API: {e}", file=sys.stderr)
        time.sleep(1.0)
    checks = evaluate(collector)
    report = format_report(collector, checks)
    print(report)
    if args.report:
        with open(args.report, "w", encoding="utf-8", newline="\n") as f:
            f.write(report)
    return 0 if all(x.result == PASS for x in checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
