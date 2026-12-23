#!/usr/bin/env python3
"""Offline acceptance test for a px4_flocking leader/follower flight log.

Written from CONTRACT.md (incl. amendments round 1, A1-A7) only -- independent of
leader_follower.py's source.

Usage:
  test_flight.py --csv FILE [--expect-leader-loss] [--north 50] [--east 0]
                 [--min-sep 2.0] [--max-cruise-error 1.5] [--stale-timeout 1.0]
                 [--offset-back 5] [--offset-right 5] [--alt 10] [--hold-time 10]
  test_flight.py --unit        # unit-test the pure functions of leader_follower.py

Exit code 0 only if every applicable criterion passes, else 1.
Stdlib only.
"""

import argparse
import csv
import math
import os
import statistics
import sys
import traceback

HEADER = (
    "t,phase,follower_mode,leader_lat,leader_lon,leader_alt,leader_vn,leader_ve,"
    "follower_lat,follower_lon,follower_alt,follower_vn,follower_ve,target_lat,"
    "target_lon,separation_m,follower_error_m,leader_age_s,leader_dist_to_b_m,"
    "leader_in_air,follower_in_air,leader_armed,follower_armed"
).split(",")

PHASES = ["preflight", "takeoff", "cruise", "hold", "land", "landed", "abort"]
PHASE_RANK = {p: i for i, p in enumerate(PHASES[:-1])}  # abort has no rank
MODES = {"follow", "hold_stale", "hold_proximity"}
BOOL_COLS = {"leader_in_air", "follower_in_air", "leader_armed", "follower_armed"}
STR_COLS = {"t", "phase", "follower_mode"}   # never empty (t is numeric but mandatory)
TARGET_COLS = ("target_lat", "target_lon", "follower_error_m")  # empty together or filled together
STALE_RULE_PHASES = ("takeoff", "cruise", "hold")  # A7

THRESH_B = 1.5             # m, "both reach B"
STALE_SPEED_MAX = 0.5      # m/s, follower speed while holding on stale data
STALE_SETTLE = 2.0         # s after first stale row before the speed check applies (A4)
POST_LOSS_EXCLUDE = 3.0    # s after data resumes excluded from cruise tracking
ALT_TOL = 1.0              # m, cruise altitude mean vs --alt
HOLD_TIME_SLACK = 1.0      # s

R_EARTH = 6371008.8  # mean Earth radius, m (independent of whatever the flight code uses)


# --------------------------------------------------------------------------- geo
def ned_between(lat1, lon1, lat2, lon2):
    """(north, east) metres of point 2 relative to point 1 (local tangent approx)."""
    latm = math.radians((lat1 + lat2) / 2.0)
    north = math.radians(lat2 - lat1) * R_EARTH
    east = math.radians(lon2 - lon1) * R_EARTH * math.cos(latm)
    return north, east


def hdist(lat1, lon1, lat2, lon2):
    """Haversine horizontal distance, m."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * R_EARTH * math.asin(min(1.0, math.sqrt(a)))


def move(lat, lon, north, east):
    """Point shifted by (north, east) metres (inverse of ned_between)."""
    lat2 = lat + math.degrees(north / R_EARTH)
    latm = math.radians((lat + lat2) / 2.0)
    lon2 = lon + math.degrees(east / (R_EARTH * math.cos(latm)))
    return lat2, lon2


def slot_offset(heading, back, right):
    """(north, east) of the follower slot relative to the leader (heading 0 = north, right of north = east)."""
    return (-back * math.cos(heading) - right * math.sin(heading),
            -back * math.sin(heading) + right * math.cos(heading))


# --------------------------------------------------------------------------- CSV
def load_csv(path):
    """Returns (rows, problems). rows are dicts with parsed values (None for empty)."""
    problems = []
    if not os.path.isfile(path):
        return None, [f"file not found: {path}"]
    with open(path, newline="") as f:
        reader = csv.reader(f)
        try:
            header = next(reader)
        except StopIteration:
            return None, ["file is empty (no header)"]
        header = [h.strip() for h in header]
        if header != HEADER:
            missing = [h for h in HEADER if h not in header]
            extra = [h for h in header if h not in HEADER]
            msg = "header does not match contract exactly"
            if missing:
                msg += f"; missing: {missing}"
            if extra:
                msg += f"; unexpected: {extra}"
            if not missing and not extra:
                msg += "; column order differs"
            return None, [msg]
        rows = []
        for lineno, raw in enumerate(reader, start=2):
            if not raw or all(not c.strip() for c in raw):
                continue
            if len(raw) != len(HEADER):
                problems.append(f"line {lineno}: {len(raw)} fields, expected {len(HEADER)}")
                continue
            cells = {n: v.strip() for n, v in zip(HEADER, raw)}
            row = {"_line": lineno, "phase": cells["phase"], "follower_mode": cells["follower_mode"]}
            pre = row["phase"] == "preflight"
            for name in HEADER:
                if name in ("phase", "follower_mode"):
                    if cells[name] == "":
                        problems.append(f"line {lineno}: empty '{name}'")
                    continue
                val = cells[name]
                if val == "":
                    row[name] = None
                    # A1: preflight may have anything empty except t/phase/follower_mode;
                    # later rows only the three target columns
                    if name == "t" or (not pre and name not in TARGET_COLS):
                        problems.append(f"line {lineno} ({row['phase']}): empty value in '{name}'")
                    continue
                try:
                    x = float(val)
                except ValueError:
                    problems.append(f"line {lineno}: non-numeric '{name}'={val!r}")
                    row[name] = None
                    continue
                if not math.isfinite(x):
                    problems.append(f"line {lineno}: non-finite '{name}'={val!r}")
                    row[name] = None
                    continue
                if name in BOOL_COLS and val not in ("0", "1"):
                    problems.append(f"line {lineno}: boolean '{name}' must be 1/0, got {val!r}")
                row[name] = x
            if not pre:
                empties = [c for c in TARGET_COLS if cells[c] == ""]
                if 0 < len(empties) < len(TARGET_COLS):
                    problems.append(f"line {lineno}: target_lat/target_lon/follower_error_m must be empty "
                                    f"together or filled together (empty: {empties})")
            if row["phase"] not in PHASES:
                problems.append(f"line {lineno}: unknown phase {row['phase']!r}")
            if row["follower_mode"] not in MODES:
                problems.append(f"line {lineno}: unknown follower_mode {row['follower_mode']!r}")
            rows.append(row)
    if not rows:
        return None, ["no data rows after header"]
    if any(r["t"] is None for r in rows):
        return None, problems + ["column 't' has missing values; cannot evaluate"]
    for a, b in zip(rows, rows[1:]):
        if b["t"] < a["t"]:
            problems.append(f"line {b['_line']}: t goes backwards ({a['t']} -> {b['t']})")
            break
    return rows, problems


# --------------------------------------------------------------------------- report helpers
class Report:
    def __init__(self):
        self.results = []

    def crit(self, name, ok, detail):
        self.results.append((name, ok))
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        for line in detail:
            print(f"         {line}")

    @property
    def all_ok(self):
        return all(ok for _, ok in self.results)


def fmt(x, nd=3):
    return "n/a" if x is None else f"{x:.{nd}f}"


def has(r, *cols):
    return all(r.get(c) is not None for c in cols)


def p95(values):
    s = sorted(values)
    if not s:
        return None
    k = 0.95 * (len(s) - 1)
    lo, hi = math.floor(k), math.ceil(k)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def hspeed(r):
    if not has(r, "follower_vn", "follower_ve"):
        return None
    return math.hypot(r["follower_vn"], r["follower_ve"])


def runs_where(rows, pred):
    """Contiguous index ranges [i0, i1] (inclusive) where pred(row) holds."""
    out, start = [], None
    for i, r in enumerate(rows):
        if pred(r):
            if start is None:
                start = i
        elif start is not None:
            out.append((start, i - 1))
            start = None
    if start is not None:
        out.append((start, len(rows) - 1))
    return out


# --------------------------------------------------------------------------- independent reference
def independent_reference(rows, args):
    """Adds r['_ierr'] (follower distance to the independently computed slot) and r['_isep']
    (3D separation from positions). Returns (a_row, b_latlon) or (None, None)."""
    a_row = None
    tk = [r for r in rows if r["phase"] == "takeoff" and has(r, "leader_lat", "leader_lon")]
    if tk:
        a_row = tk[-1]
    else:
        cr = [r for r in rows if r["phase"] == "cruise" and has(r, "leader_lat", "leader_lon")]
        if cr:
            a_row = cr[0]
    for r in rows:
        r["_ierr"] = None
        r["_isep"] = None
        if has(r, "leader_lat", "leader_lon", "follower_lat", "follower_lon", "leader_alt", "follower_alt"):
            h = hdist(r["leader_lat"], r["leader_lon"], r["follower_lat"], r["follower_lon"])
            r["_isep"] = math.hypot(h, r["leader_alt"] - r["follower_alt"])
    if a_row is None:
        return None, None
    b = move(a_row["leader_lat"], a_row["leader_lon"], args.north, args.east)
    ab = math.hypot(args.north, args.east)
    un, ue = (args.north / ab, args.east / ab) if ab > 0 else (1.0, 0.0)
    heading = math.atan2(ue, un)  # initially A->B
    for r in rows:
        # A5: update only in cruise, speed > 0.5 and positive component along A->B; frozen otherwise
        if r["phase"] == "cruise" and has(r, "leader_vn", "leader_ve"):
            vn, ve = r["leader_vn"], r["leader_ve"]
            if math.hypot(vn, ve) > 0.5 and vn * un + ve * ue > 0:
                heading = math.atan2(ve, vn)
        r["_heading"] = heading
        if has(r, "leader_lat", "leader_lon", "follower_lat", "follower_lon"):
            sl = move(r["leader_lat"], r["leader_lon"], *slot_offset(heading, args.offset_back, args.offset_right))
            r["_ierr"] = hdist(r["follower_lat"], r["follower_lon"], sl[0], sl[1])
    return a_row, b


# --------------------------------------------------------------------------- evaluation
def evaluate(path, args):
    print(f"=== test_flight: {path}")
    print(f"    expect_leader_loss={args.expect_leader_loss} B=({args.north}, {args.east}) "
          f"min_sep={args.min_sep} max_cruise_error={args.max_cruise_error} "
          f"stale_timeout={args.stale_timeout} slot back={args.offset_back} right={args.offset_right} "
          f"alt={args.alt} hold_time={args.hold_time}")
    rep = Report()
    rows, problems = load_csv(path)
    if rows is None:
        rep.crit("0. CSV readable / header matches contract", False, problems)
        print("RESULT: FAIL (cannot evaluate)")
        return False
    detail = [f"{len(rows)} data rows, t {rows[0]['t']:.2f} .. {rows[-1]['t']:.2f} s"]
    if problems:
        detail += [f"{len(problems)} problem(s), first ones:"] + problems[:5]
    rep.crit("0. CSV format (header exact, values parse, A1 empty-cell rules)", not problems, detail)
    try:
        _evaluate_rows(rows, args, rep)
    except Exception as e:  # noqa: BLE001 - never crash with a traceback on odd data
        tb = traceback.extract_tb(e.__traceback__)[-1]
        rep.crit("X. Evaluation completed", False,
                 [f"internal error {type(e).__name__}: {e} (line {tb.lineno}) -- most likely missing/odd values"])
    n_pass = sum(ok for _, ok in rep.results)
    print(f"RESULT: {'PASS' if rep.all_ok else 'FAIL'} ({n_pass}/{len(rep.results)} criteria passed)")
    return rep.all_ok


def _evaluate_rows(rows, args, rep):
    t0, t1 = rows[0]["t"], rows[-1]["t"]
    phases_seen = []
    for r in rows:
        if not phases_seen or phases_seen[-1] != r["phase"]:
            phases_seen.append(r["phase"])
    a_row, b_ll = independent_reference(rows, args)
    if a_row is None:
        print("[warn] no takeoff/cruise row with leader position: independent slot/B checks impossible")
    else:
        print(f"[info] independent reference: A = leader pos at t={a_row['t']:.2f} ({a_row['phase']}), "
              f"B = A + ({args.north}, {args.east}) m, slot = {args.offset_back} m back / "
              f"{args.offset_right} m right of A5 heading")

    # loss windows: rows in takeoff/cruise/hold with stale leader data (preflight exempt, A7)
    def stale(r):
        return (r["phase"] in STALE_RULE_PHASES and r["leader_age_s"] is not None
                and r["leader_age_s"] > args.stale_timeout)
    loss_runs = runs_where(rows, stale)

    # ---- 1. both reach B
    hold = [r for r in rows if r["phase"] == "hold"]
    if not hold:
        rep.crit("1. Both reach B (end of hold)", False, ["no rows with phase 'hold'"])
    else:
        last = hold[-1]
        ld = last["leader_dist_to_b_m"]
        fe = last["follower_error_m"]
        ie = last["_ierr"]
        ld_ind = (hdist(last["leader_lat"], last["leader_lon"], *b_ll)
                  if b_ll and has(last, "leader_lat", "leader_lon") else None)
        mx = lambda key: max((r[key] for r in hold if r.get(key) is not None), default=None)
        vals = [ld, fe, ie, ld_ind]
        ok = all(v is not None and v < THRESH_B for v in vals)
        rep.crit("1. Both reach B (end of hold)", ok, [
            f"hold: {len(hold)} rows, {hold[0]['t']:.2f}..{last['t']:.2f} s",
            f"leader->B  logged leader_dist_to_b_m = {fmt(ld)}, independent = {fmt(ld_ind)} (< {THRESH_B}); "
            f"logged max during hold {fmt(mx('leader_dist_to_b_m'))}",
            f"follower   logged follower_error_m = {fmt(fe)}, independent slot error = {fmt(ie)} (< {THRESH_B}); "
            f"max during hold logged {fmt(mx('follower_error_m'))} / independent {fmt(mx('_ierr'))}",
        ])

    # ---- 2. both landed
    fr = rows[-1]
    flags = {k: fr[k] for k in ("leader_in_air", "follower_in_air", "leader_armed", "follower_armed")}
    ranked = [p for p in phases_seen if p in PHASE_RANK]
    order_ok = all(PHASE_RANK[a] <= PHASE_RANK[b] for a, b in zip(ranked, ranked[1:]))
    ok = (all(v == 0 for v in flags.values()) and "landed" in phases_seen
          and fr["phase"] == "landed" and order_ok)
    rep.crit("2. Both landed and disarmed", ok, [
        "final row: " + ", ".join(f"{k}={fmt(v, 0)}" for k, v in flags.items()) + f", phase={fr['phase']}",
        "phase sequence: " + " -> ".join(phases_seen) + ("" if order_ok else "  (OUT OF ORDER)"),
    ])

    # ---- 3. separation: min(logged, recomputed)
    logged = [(r["separation_m"], r["t"], r["phase"]) for r in rows if r["separation_m"] is not None]
    recomp = [(r["_isep"], r["t"], r["phase"]) for r in rows if r["_isep"] is not None]
    if not logged and not recomp:
        rep.crit("3. Minimum separation", False, ["no separation values"])
    else:
        ml = min(logged) if logged else None
        mr = min(recomp) if recomp else None
        worst = min(x for x in (ml, mr) if x is not None)
        rep.crit("3. Minimum separation (min of logged and recomputed)", worst[0] >= args.min_sep, [
            f"logged separation_m min = " + (f"{ml[0]:.3f} m at t={ml[1]:.2f} s ({ml[2]})" if ml else "n/a"),
            f"recomputed from positions (3D, alt rel. to own home) min = "
            + (f"{mr[0]:.3f} m at t={mr[1]:.2f} s ({mr[2]})" if mr else "n/a"),
            f"used: {worst[0]:.3f} m; limit >= {args.min_sep}",
        ])

    # ---- 4. cruise tracking (independent slot AND logged error)
    excl = []
    if args.expect_leader_loss:
        for i0, i1 in loss_runs:
            ts = rows[i0]["t"] - rows[i0]["leader_age_s"]  # data froze here
            te = rows[i1 + 1]["t"] if i1 + 1 < len(rows) else rows[i1]["t"]
            excl.append((ts, te + POST_LOSS_EXCLUDE))
    cruise_all = [r for r in rows if r["phase"] == "cruise"]
    cand = [r for r in cruise_all if r["follower_mode"] == "follow"
            and not any(a <= r["t"] <= b for a, b in excl)]
    sel_i = [r["_ierr"] for r in cand if r["_ierr"] is not None]
    sel_l = [r["follower_error_m"] for r in cand if r["follower_error_m"] is not None]
    if not cruise_all:
        rep.crit("4. Cruise tracking", False, ["no rows with phase 'cruise'"])
    elif not sel_i or not sel_l:
        rep.crit("4. Cruise tracking", False, [
            f"{len(cruise_all)} cruise rows, {len(cand)} in follow mode outside exclusions; usable independent "
            f"errors {len(sel_i)}, logged errors {len(sel_l)}"])
    else:
        mi, mlg = statistics.fmean(sel_i), statistics.fmean(sel_l)
        dur = cruise_all[-1]["t"] - cruise_all[0]["t"]
        d = [f"independent slot error: mean {mi:.3f} m (< {args.max_cruise_error}); max {max(sel_i):.3f}; "
             f"p95 {p95(sel_i):.3f}; {len(sel_i)} rows",
             f"logged follower_error_m: mean {mlg:.3f} m (< {args.max_cruise_error}); max {max(sel_l):.3f}; "
             f"p95 {p95(sel_l):.3f}; {len(sel_l)} rows",
             f"{len(cand)} of {len(cruise_all)} cruise rows used; cruise duration {dur:.2f} s"]
        if args.expect_leader_loss:
            d.append("excluded (data frozen .. resumed + %.0f s): " % POST_LOSS_EXCLUDE
                     + (", ".join(f"{a:.2f}..{b:.2f} s" for a, b in excl) or "none"))
        rep.crit("4. Cruise tracking", mi < args.max_cruise_error and mlg < args.max_cruise_error, d)

    # ---- 5. no abort / no proximity hold
    n_abort = sum(1 for r in rows if r["phase"] == "abort")
    n_prox = sum(1 for r in rows if r["follower_mode"] == "hold_proximity")
    first_abort = next((r["t"] for r in rows if r["phase"] == "abort"), None)
    rep.crit("5. No abort, no hold_proximity", n_abort == 0 and n_prox == 0, [
        f"abort rows = {n_abort}" + (f" (first at t={first_abort:.2f} s)" if first_abort is not None else ""),
        f"hold_proximity rows = {n_prox}",
    ])

    # ---- 6. leader loss (only with --expect-leader-loss)
    n_stale = sum(b - a + 1 for a, b in loss_runs)
    if args.expect_leader_loss:
        d, ok = [], True
        if not loss_runs:
            ok = False
            d.append(f"no takeoff/cruise/hold row with leader_age_s > {args.stale_timeout}")
        for k, (i0, i1) in enumerate(loss_runs, 1):
            ts = rows[i0]["t"]
            resumed = i1 + 1 < len(rows)
            te = rows[i1 + 1]["t"] if resumed else rows[i1]["t"]
            seg = rows[i0:i1 + 1]
            bad_mode = [r for r in seg if r["follower_mode"] != "hold_stale"]
            win = [r for r in seg if r["t"] >= ts + STALE_SETTLE]
            spd = [(hspeed(r), r["t"]) for r in win if hspeed(r) is not None]
            mx = max(spd) if spd else None
            freeze = ts - rows[i0]["leader_age_s"]
            follow_after = next((r["t"] for r in rows[i1 + 1:] if r["follower_mode"] == "follow"), None)
            d.append(f"loss #{k}: stale rows t={ts:.2f}..{rows[i1]['t']:.2f} s, data resumes at "
                     f"{'t=%.2f s' % te if resumed else 'NEVER (end of file)'}; stale duration "
                     f"{te - ts:.2f} s (data frozen since ~t={freeze:.2f}, total {te - freeze:.2f} s); "
                     f"max leader_age_s {max(r['leader_age_s'] for r in seg):.2f}")
            d.append(f"   rows not hold_stale: {len(bad_mode)} of {len(seg)}"
                     + (f" (first t={bad_mode[0]['t']:.2f} mode={bad_mode[0]['follower_mode']})" if bad_mode else ""))
            if mx is None:
                d.append(f"   speed window (t>={ts + STALE_SETTLE:.2f}): no rows (loss too short to check; use D >= 5 s)")
                ok = False
            else:
                d.append(f"   follower max horizontal speed in window {ts + STALE_SETTLE:.2f}..{rows[i1]['t']:.2f} s"
                         f" = {mx[0]:.3f} m/s at t={mx[1]:.2f} (< {STALE_SPEED_MAX}), {len(spd)} rows")
                if mx[0] >= STALE_SPEED_MAX:
                    ok = False
            d.append("   follow resumes: " + ("t=%.2f s (%.2f s after data)" % (follow_after, follow_after - te)
                                              if follow_after is not None else "NO"))
            if bad_mode or not resumed or follow_after is None:
                ok = False
        rep.crit("6. Leader-loss handling", ok, d)
    else:
        print(f"[info] 6. Leader-loss handling not checked (no --expect-leader-loss); "
              f"stale takeoff/cruise/hold rows: {n_stale}")

    # ---- 7. A7 row rule, every run
    viol = [r for i0, i1 in loss_runs for r in rows[i0:i1 + 1] if r["follower_mode"] != "hold_stale"]
    rep.crit("7. Stale rule: leader_age_s > timeout => hold_stale (takeoff/cruise/hold)", not viol, [
        f"stale rows {n_stale}, violations {len(viol)}"
        + (f" (first t={viol[0]['t']:.2f} phase={viol[0]['phase']} mode={viol[0]['follower_mode']} "
           f"age={viol[0]['leader_age_s']:.2f})" if viol else "")])

    # ---- 8. hold duration
    if hold:
        nxt = next((r["t"] for r in rows if r["t"] > hold[-1]["t"]), None)
        hdur = (nxt if nxt is not None else hold[-1]["t"]) - hold[0]["t"]
        rep.crit("8. Hold duration", hdur >= args.hold_time - HOLD_TIME_SLACK,
                 [f"hold lasted {hdur:.2f} s (>= {args.hold_time - HOLD_TIME_SLACK:.1f} = --hold-time - 1)"])
    else:
        rep.crit("8. Hold duration", False, ["no hold phase"])

    # ---- 9. cruise altitude
    la = [r["leader_alt"] for r in cruise_all if r["leader_alt"] is not None]
    fa = [r["follower_alt"] for r in cruise_all if r["follower_alt"] is not None]
    if not la or not fa:
        rep.crit("9. Cruise altitude", False, ["no cruise altitude values"])
    else:
        ml_, mf_ = statistics.fmean(la), statistics.fmean(fa)
        rep.crit("9. Cruise altitude", abs(ml_ - args.alt) <= ALT_TOL and abs(mf_ - args.alt) <= ALT_TOL, [
            f"mean cruise alt leader {ml_:.2f} m, follower {mf_:.2f} m (within {ALT_TOL} of {args.alt}); "
            f"ranges leader {min(la):.2f}..{max(la):.2f}, follower {min(fa):.2f}..{max(fa):.2f}"])

    # ---- consistency / summary (informational)
    mism = []
    for r in rows:
        if has(r, "target_lat", "target_lon", "follower_error_m", "follower_lat", "follower_lon"):
            e = hdist(r["follower_lat"], r["follower_lon"], r["target_lat"], r["target_lon"])
            mism.append(abs(e - r["follower_error_m"]))
    if mism:
        print(f"[info] follower_error_m vs recomputed follower->target_* distance: max |diff| {max(mism):.3f} m"
              + ("  (WARNING: > 0.2 m)" if max(mism) > 0.2 else ""))
    air = [r["t"] for r in rows if r["leader_in_air"] == 1 or r["follower_in_air"] == 1]
    ft = (air[-1] - air[0]) if air else 0.0
    pos = [r for r in cruise_all if has(r, "leader_lat", "leader_lon")]
    cdist = sum(hdist(a["leader_lat"], a["leader_lon"], b["leader_lat"], b["leader_lon"])
                for a, b in zip(pos, pos[1:]))
    disp = hdist(pos[0]["leader_lat"], pos[0]["leader_lon"], pos[-1]["leader_lat"], pos[-1]["leader_lon"]) if pos else 0.0
    span = t1 - t0
    dts = [b["t"] - a["t"] for a, b in zip(rows, rows[1:])]
    print("[stats] log duration %.2f s; total flight time (any drone in air) %.2f s" % (span, ft))
    print("[stats] leader cruise path length %.2f m (straight-line %.2f m; |A->B| = %.2f m)"
          % (cdist, disp, math.hypot(args.north, args.east)))
    if dts:
        print("[stats] sample rate %.2f rows/s (median dt %.4f s, max dt %.4f s; contract 20 rows/s)"
              % ((len(rows) - 1) / span if span > 0 else float("nan"), statistics.median(dts), max(dts)))


# --------------------------------------------------------------------------- unit mode
def unit_tests():
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, here)
    try:
        import leader_follower as lf
    except Exception as e:  # noqa: BLE001
        print(f"[FAIL] import leader_follower: {type(e).__name__}: {e}")
        return False
    lat0, lon0 = 47.397742, 8.545594
    tol = 0.05
    ok_all = True

    def check(name, got, exp, strict=False):
        # Absolute checks allow 0.5 % scale error on top of 0.05 m, so a different (valid)
        # Earth-radius choice is not a failure; the round-trip check is strict (< 0.05 m).
        nonlocal ok_all
        err = math.hypot(got[0] - exp[0], got[1] - exp[1])
        lim = tol if strict else tol + 0.005 * math.hypot(*exp)
        ok = err < lim
        ok_all &= ok
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: got N={got[0]:+.4f} E={got[1]:+.4f}, "
              f"expected N={exp[0]:+.4f} E={exp[1]:+.4f}, err {err:.4f} m (< {lim:.3f})")

    def run(name, fn):
        nonlocal ok_all
        try:
            fn()
        except Exception as e:  # noqa: BLE001
            ok_all = False
            print(f"[FAIL] {name}: {type(e).__name__}: {e}")

    for n, e in [(5, 0), (0, 5), (50, 0), (-30, 40)]:
        run(f"offset_latlon({n},{e})", lambda n=n, e=e: check(
            f"offset_latlon N={n} E={e}", ned_between(lat0, lon0, *lf.offset_latlon(lat0, lon0, n, e)), (n, e)))
    for n, e in [(5, 5), (-50, 0), (12, -7)]:
        p2 = move(lat0, lon0, n, e)
        run(f"ned_offset({n},{e})", lambda n=n, e=e, p2=p2: check(
            f"ned_offset N={n} E={e} (pos2 rel. pos1)", lf.ned_offset(lat0, lon0, p2[0], p2[1]), (n, e)))
    for n, e in [(5, 5), (50, 0), (-20, 33), (0.3, -0.2)]:
        run(f"roundtrip({n},{e})", lambda n=n, e=e: check(
            f"ned_offset(offset_latlon) round-trip N={n} E={e}",
            lf.ned_offset(lat0, lon0, *lf.offset_latlon(lat0, lon0, n, e)), (n, e), strict=True))
    for h, exp in [(0.0, (-5, 5)), (math.pi / 2, (-5, -5)), (math.pi, (5, -5)),
                   (-math.pi / 2, (5, 5)), (math.pi / 4, (-math.sqrt(50), 0))]:
        run(f"follower_target(h={h:.3f})", lambda h=h, exp=exp: check(
            f"follower_target heading={math.degrees(h):+.0f} deg back=5 right=5",
            ned_between(lat0, lon0, *lf.follower_target(lat0, lon0, h, 5, 5)), exp))
    h = math.radians(30)
    run("follower_target generic", lambda: check(
        "follower_target heading=+30 deg back=3 right=0",
        ned_between(lat0, lon0, *lf.follower_target(lat0, lon0, h, 3, 0)),
        (-3 * math.cos(h), -3 * math.sin(h))))
    print(f"UNIT RESULT: {'PASS' if ok_all else 'FAIL'}")
    return ok_all


# --------------------------------------------------------------------------- self-test
def synth_flight(path, scenario, north=50.0, east=0.0, dt=0.05):
    """Write a synthetic amended-contract CSV.
    scenario: good | sepdip | loss_hold | loss_moving | wrongside | mislabel"""
    a_lat, a_lon = 47.397742, 8.545594            # leader home / point A
    fh_lat, fh_lon = 47.397742, 8.545660          # follower home (~5 m east)
    f0n, f0e = ned_between(a_lat, a_lon, fh_lat, fh_lon)
    alt, speed, back = 10.0, 3.0, 5.0
    right = -5.0 if scenario == "wrongside" else 5.0   # wrongside: flies (and logs) the LEFT slot
    acc, brake = 1.0, 2.5                         # leader accel (A6), follower braking decel
    dist_ab = math.hypot(north, east)
    un, ue = north / dist_ab, east / dist_ab
    T_PRE, T_NODATA, T_TO, T_HOLD, T_LAND, T_LANDED = 2.0, 1.0, 8.0, 10.0, 6.0, 2.0
    lossy = scenario in ("loss_hold", "loss_moving", "mislabel")
    loss_t, loss_d = 3.0, 5.0                     # relative to cruise start (A4: D >= 5)
    stale_to, k = 1.0, 1.2

    rows = []
    t, hd = 0.0, math.atan2(ue, un)
    fn, fe = f0n, f0e
    fvn = fve = 0.0
    s = v = 0.0
    seen = None
    hold_pt, braking = None, False
    t_cr0, t_arr = T_PRE + T_TO, None
    while True:
        # ---- leader truth / phase
        if t < T_PRE:
            phase = "preflight"
        elif t < t_cr0:
            phase = "takeoff"
        elif t_arr is None:
            phase = "cruise"
        elif t < t_arr + T_HOLD:
            phase = "hold"
        elif t < t_arr + T_HOLD + T_LAND:
            phase = "land"
        elif t < t_arr + T_HOLD + T_LAND + T_LANDED:
            phase = "landed"
        else:
            break
        if phase == "cruise":
            v = min(v + acc * dt, speed, math.sqrt(2 * acc * max(0.0, dist_ab - s)))
            s += v * dt
            if dist_ab - s < 0.02:
                s, v, t_arr = dist_ab, 0.0, t + dt
        if phase == "takeoff":
            l_alt = min(alt, alt * (t - T_PRE) / 5.0)
        elif phase == "land":
            l_alt = max(0.0, alt * (1 - (t - t_arr - T_HOLD) / 5.0))
        elif phase in ("preflight", "landed"):
            l_alt = 0.0
        else:
            l_alt = alt
        ln = s * un + 0.05 * math.sin(1.3 * t)
        le = s * ue + 0.05 * math.cos(0.7 * t)
        lvn, lve = v * un, v * ue
        nodata = t < T_NODATA

        # ---- follower's view of leader (with injected loss)
        in_loss = lossy and t_cr0 + loss_t <= t < t_cr0 + loss_t + loss_d
        if not in_loss or seen is None:
            seen = (ln, le, lvn, lve, t - 0.02)
        age = t - seen[4]
        sn, se, svn, sve = seen[:4]
        if phase == "cruise" and math.hypot(svn, sve) > 0.5 and svn * un + sve * ue > 0:   # A5
            hd = math.atan2(sve, svn)
        tgt = None
        if nodata:
            mode = "hold_stale"                       # A2
        elif phase == "preflight":
            mode = "follow"
        elif age > stale_to and phase in STALE_RULE_PHASES:
            mode = "hold_stale"
            if hold_pt is None:                       # onset: brake to a stop, hold there
                sp = math.hypot(fvn, fve)
                dstop = sp * sp / (2 * brake)
                hold_pt = (fn + (fvn / sp * dstop if sp else 0), fe + (fve / sp * dstop if sp else 0))
                braking = sp > 0.05
            tgt = hold_pt
        else:
            hold_pt, braking = None, False
            mode = "follow"
            dn, de = sn + svn * age, se + sve * age   # A3 dead reckoning
            o = slot_offset(hd, back, right)
            tgt = (dn + o[0], de + o[1])

        # ---- follower dynamics
        if phase in ("preflight", "landed"):
            fvn = fve = 0.0
        elif mode == "hold_stale" and scenario == "loss_moving":
            fvn, fve = svn, sve                       # bug: keeps flying on stale feed-forward
        elif mode == "hold_stale" and braking:
            sp = math.hypot(fvn, fve)
            nsp = max(0.0, sp - brake * dt)
            if nsp < 0.05:
                braking, fvn, fve = False, 0.0, 0.0
            else:
                fvn, fve = fvn * nsp / sp, fve * nsp / sp
        elif mode == "hold_stale":
            fvn, fve = k * (tgt[0] - fn), k * (tgt[1] - fe)
        else:
            cvn = svn + k * (tgt[0] - fn)
            cve = sve + k * (tgt[1] - fe)
            c = math.hypot(cvn, cve)
            if c > 8.0:
                cvn, cve = cvn * 8 / c, cve * 8 / c
            fvn, fve = cvn, cve
        fn += fvn * dt
        fe += fve * dt
        logged_mode = "follow" if (scenario == "mislabel" and mode == "hold_stale" and not nodata) else mode
        rows.append(dict(t=t, phase=phase, mode=logged_mode, ln=ln, le=le, l_alt=l_alt, lvn=lvn, lve=lve,
                         fn=fn, fe=fe, f_alt=l_alt, tgt=tgt, age=age, nodata=nodata,
                         air=int(phase not in ("preflight", "landed"))))
        t = round(t + dt, 6)

    if scenario == "sepdip":
        tc = t_cr0 + 8.0
        pk = min(rows, key=lambda r: abs(r["t"] - tc))
        smin = 1.8 / math.hypot(pk["fn"] - pk["ln"], pk["fe"] - pk["le"])
        for r in rows:
            x = r["t"] - tc
            if abs(x) < 1.0:
                sc = 1 - (1 - smin) * math.cos(x * math.pi / 2) ** 2
                r["fn"] = r["ln"] + (r["fn"] - r["ln"]) * sc
                r["fe"] = r["le"] + (r["fe"] - r["le"]) * sc
    prev = None
    for r in rows:
        if prev is None or prev["nodata"]:
            r["fvn"] = r["fve"] = 0.0
        else:
            r["fvn"] = (r["fn"] - prev["fn"]) / dt
            r["fve"] = (r["fe"] - prev["fe"]) / dt
        prev = r

    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(HEADER)
        for r in rows:
            flags = [r["air"]] * 4
            if r["nodata"]:   # A1: preflight with no data yet
                w.writerow(["%.3f" % r["t"], r["phase"], r["mode"]] + [""] * 16 + flags)
                continue
            llat, llon = move(a_lat, a_lon, r["ln"], r["le"])
            flat, flon = move(a_lat, a_lon, r["fn"], r["fe"])
            sep = math.hypot(math.hypot(r["fn"] - r["ln"], r["fe"] - r["le"]), r["l_alt"] - r["f_alt"])
            if r["tgt"] is None:
                tlat = tlon = ferr = ""
            else:
                tl = move(a_lat, a_lon, *r["tgt"])
                tlat, tlon = "%.8f" % tl[0], "%.8f" % tl[1]
                ferr = "%.3f" % math.hypot(r["fn"] - r["tgt"][0], r["fe"] - r["tgt"][1])
            w.writerow(["%.3f" % r["t"], r["phase"], r["mode"],
                        "%.8f" % llat, "%.8f" % llon, "%.3f" % r["l_alt"], "%.3f" % r["lvn"], "%.3f" % r["lve"],
                        "%.8f" % flat, "%.8f" % flon, "%.3f" % r["f_alt"], "%.3f" % r["fvn"], "%.3f" % r["fve"],
                        tlat, tlon, "%.3f" % sep, ferr, "%.3f" % r["age"],
                        "%.3f" % math.hypot(north - r["ln"], east - r["le"])] + flags)


def selftest(base_args):
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs", "selftest")
    os.makedirs(out, exist_ok=True)
    cases = [  # (file, scenario, --expect-leader-loss, expected pass)
        ("a_good", "good", False, True),
        ("b_sepdip", "sepdip", False, False),
        ("c_loss_hold", "loss_hold", True, True),
        ("d_loss_moving", "loss_moving", True, False),
        ("g_wrong_side", "wrongside", False, False),
        ("h_stale_mislabelled", "mislabel", False, False),
    ]
    summary = []
    for name, scen, loss, exp in cases:
        p = os.path.join(out, name + ".csv")
        synth_flight(p, scen)
        a = argparse.Namespace(**vars(base_args))
        a.expect_leader_loss = loss
        summary.append((name, exp, evaluate(p, a)))
        print()
    # malformed inputs must fail clearly
    bad_hdr = os.path.join(out, "e_bad_header.csv")
    with open(bad_hdr, "w") as f:
        f.write(",".join(HEADER[:-1] + ["follower_armd"]) + "\n0,preflight,follow\n")
    summary.append(("e_bad_header", False, evaluate(bad_hdr, base_args)))
    print()
    empty = os.path.join(out, "f_header_only.csv")
    with open(empty, "w") as f:
        f.write(",".join(HEADER) + "\n")
    summary.append(("f_header_only", False, evaluate(empty, base_args)))
    print()
    # empty cells in cruise rows: must FAIL cleanly (no traceback)
    holes = os.path.join(out, "i_cruise_holes.csv")
    with open(os.path.join(out, "a_good.csv"), newline="") as f:
        data = list(csv.reader(f))
    ci = [i for i, r in enumerate(data) if i and r[1] == "cruise"]
    for i in ci[10:20]:
        for col in ("leader_lat", "follower_vn", "separation_m", "leader_age_s"):
            data[i][HEADER.index(col)] = ""
    with open(holes, "w", newline="") as f:
        csv.writer(f).writerows(data)
    summary.append(("i_cruise_holes", False, evaluate(holes, base_args)))
    print("\n=== SELFTEST SUMMARY")
    ok = True
    for name, exp, got in summary:
        good = exp == got
        ok &= good
        print(f"  {name:20s} expected {'PASS' if exp else 'FAIL'}, got {'PASS' if got else 'FAIL'} -> "
              f"{'OK' if good else 'WRONG'}")
    print(f"SELFTEST: {'OK' if ok else 'BROKEN'}")
    return ok


# --------------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description="Evaluate a px4_flocking leader/follower flight CSV.")
    ap.add_argument("--csv", help="flight CSV to evaluate")
    ap.add_argument("--expect-leader-loss", action="store_true",
                    help="the run used --test-leader-loss; check stale-data handling")
    ap.add_argument("--north", type=float, default=50.0, help="B north of A, m (default 50)")
    ap.add_argument("--east", type=float, default=0.0, help="B east of A, m (default 0)")
    ap.add_argument("--min-sep", type=float, default=2.0, help="minimum separation, m (default 2.0)")
    ap.add_argument("--max-cruise-error", type=float, default=1.5,
                    help="max mean follower error during cruise, m (default 1.5)")
    ap.add_argument("--stale-timeout", type=float, default=1.0, help="leader data age limit, s (default 1.0)")
    ap.add_argument("--offset-back", type=float, default=5.0, help="slot distance behind leader, m (default 5)")
    ap.add_argument("--offset-right", type=float, default=5.0, help="slot distance right of leader, m (default 5)")
    ap.add_argument("--alt", type=float, default=10.0, help="expected cruise altitude, m (default 10)")
    ap.add_argument("--hold-time", type=float, default=10.0, help="expected hold at B, s (default 10)")
    ap.add_argument("--unit", action="store_true", help="unit-test leader_follower's pure functions")
    ap.add_argument("--selftest", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    if args.selftest:
        return 0 if selftest(args) else 1
    ok, ran = True, False
    if args.unit:
        ran = True
        ok &= unit_tests()
    if args.csv:
        if ran:
            print()
        ran = True
        ok &= evaluate(args.csv, args)
    if not ran:
        ap.error("give --csv FILE and/or --unit")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
