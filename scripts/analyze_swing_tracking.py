#!/usr/bin/env python3
"""Canonical realRobot() swing tracking & impact evaluation for HammeringTask_Torque.

Usage:
  ./scripts/analyze_swing_tracking.py <log1.bin> [log2.bin ...] [--timeline] [--json] [--swing N]

IMPORTANT METRIC DISCIPLINE:
  - Always evaluate impact & tracking accuracy on `realRobot()` ("Hammer tip position real robot [m]"),
    NEVER on commanded `robot()` ("Hammer tip position [m]"), which DOB intentionally offsets.
  - All position errors are reported in millimeters (mm), angles in degrees (deg), forces in Newtons (N).
  - Extracts only required keys into a temporary directory (safe for multi-GB .bin logs).
"""

import argparse
import csv
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

KEY_ALIASES = {
    "Hammer/swing_exit_reason": "HammeringSwing_exit_reason",
    "Hammer/dob_active": "sag_comp_active",
    "Hammer/tip_position": "Hammer tip position [m]",
    "Hammer/tip_position_real": "Hammer tip position real robot [m]",
    "Hammer/tip_velocity": "Hammer tip velocity [m/s]",
    "Hammer/tip_ref_velocity": "Hammer tip reference bezier velocity [m/s]",
    "Hammer/nominal_bspline_pos": "nominal_bspline_pos",
    "Hammer/control_target_pos": "control_target_pos",
    "Hammer/nail_target_position": "nail_target_position",
    "Hammer/sim_true_nail_pos": "sim_true_nail_pos",
    "Hammer/dob_dynamic_offset": "dynamic_comp_offset",
    "Hammer/dob_dynamic_vel": "dynamic_comp_vel",
    "Hammer/dob_integral_offset": "dob_integral_offset",
    "Tasks/Hammering/vector_orientation_error": "vector_orientation_error",
    "Tasks/Hammering/vector_orientation_active_weight": "vector_orientation_active_weight",
    "Sensors/LeftHandForceSensor/comp_force": "LeftHandForceSensor_comp_force",
    "Sensors/BertecForceSensor/force": "BertecForceSensor_force",
    "Constraints/PeakTorqueCBF/active": "peak_torque_cbf_active",
    "Constraints/PeakTorqueCBF/min_slack": "peak_torque_cbf_min_slack",
}

REQUIRED_KEYS = [
    "t",
    "Executor_Hammer::HammeringFSM",
    "qIn",
    "qOut",
] + list(KEY_ALIASES.keys()) + list(KEY_ALIASES.values())

GATES = {
    "early_xy_peak_mm": 6.0,
    "full_xy_rms_mm": 5.0,
    "impact_real_nail_xy_mm": 2.5,
    "lateral_force_ratio": 0.25,
    "impact_ori_deg": 2.0,
    "midair_force_n": 50.0,
}


def v3(row, prefix):
    kx = f"{prefix}_x"
    if kx not in row:
        return (0.0, 0.0, 0.0)
    return (float(row[kx]), float(row[f"{prefix}_y"]), float(row[f"{prefix}_z"]))


def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def xy(v):
    return math.hypot(v[0], v[1])


def norm3(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def rms(arr):
    return math.sqrt(sum(x * x for x in arr) / max(1, len(arr)))


def fmt_mm(v):
    return f"({v[0]*1000:+6.2f}, {v[1]*1000:+6.2f}, {v[2]*1000:+6.2f}) mm [xy={xy(v)*1000:5.2f} mm]"


def extract_rows(bin_path: Path):
    with tempfile.TemporaryDirectory(prefix="hammer_analyze_") as tmp:
        out_bin = Path(tmp) / "extracted.bin"
        out_log = Path(tmp) / "extracted.log"
        cmd = ["mc_bin_utils", "extract", str(bin_path), str(out_bin), "--keys"] + REQUIRED_KEYS
        res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"mc_bin_utils extract failed on {bin_path}: {res.stderr.strip()}")
        res2 = subprocess.run(
            ["mc_bin_to_log", str(out_bin), str(out_log)],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        if res2.returncode != 0:
            raise RuntimeError(f"mc_bin_to_log failed on {bin_path}: {res2.stderr.strip()}")
        with open(out_log, "r") as f:
            rows = list(csv.DictReader(f, delimiter=";"))
        for r in rows:
            for new_k, old_k in KEY_ALIASES.items():
                if old_k not in r and new_k in r:
                    r[old_k] = r[new_k]
                for suf in ("_x", "_y", "_z"):
                    if (old_k + suf) not in r and (new_k + suf) in r:
                        r[old_k + suf] = r[new_k + suf]
        return rows


def find_swings(rows):
    swings = []
    in_swing = False
    i0 = 0
    for i, r in enumerate(rows):
        st = r.get("Executor_Hammer::HammeringFSM", "")
        if st == "Hammer::Swing" and not in_swing:
            in_swing = True
            i0 = i
        elif st != "Hammer::Swing" and in_swing:
            swings.append((i0, i - 1))
            in_swing = False
    if in_swing:
        swings.append((i0, len(rows) - 1))
    return swings


def analyze_swing(rows, i0, i1, swing_idx, include_timeline=False):
    t0 = float(rows[i0]["t"])
    t1 = float(rows[i1]["t"])
    dur = t1 - t0
    exit_reason = rows[min(i1 + 1, len(rows) - 1)].get("HammeringSwing_exit_reason", "")

    nail_tgt = v3(rows[i1], "nail_target_position")
    true_nail = v3(rows[i1], "sim_true_nail_pos")
    has_true_nail = norm3(true_nail) > 1e-6

    early_xy = []
    full_xy = []
    down_xy = []
    qp_lag_xy = []
    arm_lag_xy = []
    midair_lh = []
    sat_cnt = 0
    cbf_cnt = 0
    cbf_min_slack = float("inf")

    for idx in range(i0, i1 + 1):
        r = rows[idx]
        dt_s = float(r["t"]) - t0
        nom = v3(r, "nominal_bspline_pos")
        ctrl = v3(r, "control_target_pos")
        cmd = v3(r, "Hammer tip position [m]")
        real = v3(r, "Hammer tip position real robot [m]")
        dco = v3(r, "dynamic_comp_offset")
        vnom = v3(r, "Hammer tip reference bezier velocity [m/s]")
        lhf = v3(r, "LeftHandForceSensor_comp_force")

        e_real_nom = xy(vsub(real, nom))
        full_xy.append(e_real_nom)
        qp_lag_xy.append(xy(vsub(cmd, ctrl)))
        arm_lag_xy.append(xy(vsub(real, cmd)))
        if dt_s <= 0.20 + 1e-6:
            early_xy.append(e_real_nom)
        if vnom[2] < -0.05:
            down_xy.append(e_real_nom)
        if 0.05 <= dt_s <= max(0.05, dur - 0.05):
            midair_lh.append(norm3(lhf))
        if xy(dco) >= 0.0295 or abs(dco[2]) >= 0.0345:
            sat_cnt += 1
        if int(float(r.get("peak_torque_cbf_active", 0))) > 0:
            cbf_cnt += 1
            slack = float(r.get("peak_torque_cbf_min_slack", 999.0))
            if slack < cbf_min_slack:
                cbf_min_slack = slack

    # Joint tracking lag (qIn - qOut) across all logged joints
    qin_cols = [c for c in rows[i0].keys() if c.startswith("qIn_")]
    joint_lag_top = []
    for c in qin_cols:
        jname = c[4:]
        cout = "qOut_" + jname
        if cout not in rows[i0]:
            continue
        diffs = [math.degrees(float(rows[idx][c]) - float(rows[idx][cout])) for idx in range(i0, i1 + 1)]
        joint_lag_top.append((max(abs(x) for x in diffs), jname, diffs[-1]))
    joint_lag_top.sort(reverse=True)

    # Impact tick (last tick of Hammer::Swing)
    ri = rows[i1]
    nom_i = v3(ri, "nominal_bspline_pos")
    ctrl_i = v3(ri, "control_target_pos")
    cmd_i = v3(ri, "Hammer tip position [m]")
    real_i = v3(ri, "Hammer tip position real robot [m]")
    dco_i = v3(ri, "dynamic_comp_offset")
    dio_i = v3(ri, "dob_integral_offset")
    vcmd_i = v3(ri, "Hammer tip velocity [m/s]")
    vnom_i = v3(ri, "Hammer tip reference bezier velocity [m/s]")
    ori_deg = math.degrees(float(ri.get("vector_orientation_error", 0.0)))

    ref_nail = true_nail if has_true_nail else nail_tgt
    real_vs_nail = vsub(real_i, ref_nail)
    cmd_vs_nail = vsub(cmd_i, ref_nail)
    real_vs_cmd = vsub(real_i, cmd_i)
    real_vs_nom = vsub(real_i, nom_i)

    # Peak impact forces in [-15 ms, +80 ms] around impact
    lh_win = []
    bf_win = []
    for idx in range(max(0, i1 - 15), min(len(rows), i1 + 80)):
        rf = rows[idx]
        dt_imp = float(rf["t"]) - t1
        lhf = v3(rf, "LeftHandForceSensor_comp_force")
        bff = v3(rf, "BertecForceSensor_force")
        lh_win.append((dt_imp, lhf, norm3(lhf)))
        bf_win.append((dt_imp, bff, norm3(bff)))
    pk_lh = max(lh_win, key=lambda x: x[2])
    pk_bf = max(bf_win, key=lambda x: x[2])
    lh_ratio = xy(pk_lh[1]) / max(1e-3, abs(pk_lh[1][2]))
    bf_ratio = xy(pk_bf[1]) / max(1e-3, abs(pk_bf[1][2])) if pk_bf[2] > 1.0 else None

    early_peak_mm = max(early_xy) * 1000.0 if early_xy else 0.0
    full_rms_mm = rms(full_xy) * 1000.0
    full_max_mm = max(full_xy) * 1000.0
    down_rms_mm = rms(down_xy) * 1000.0 if down_xy else 0.0
    qp_rms_mm = rms(qp_lag_xy) * 1000.0
    qp_max_mm = max(qp_lag_xy) * 1000.0
    arm_rms_mm = rms(arm_lag_xy) * 1000.0
    arm_max_mm = max(arm_lag_xy) * 1000.0
    impact_real_xy_mm = xy(real_vs_nail) * 1000.0
    impact_cmd_xy_mm = xy(cmd_vs_nail) * 1000.0
    midair_max_n = max(midair_lh) if midair_lh else 0.0

    # Gates (use Bertec ratio if connected/nonzero, else LH ratio)
    active_ratio = bf_ratio if bf_ratio is not None else lh_ratio
    gates_pass = {
        "early_xy_peak": early_peak_mm < GATES["early_xy_peak_mm"],
        "full_xy_rms": full_rms_mm < GATES["full_xy_rms_mm"],
        "impact_real_xy": impact_real_xy_mm < GATES["impact_real_nail_xy_mm"],
        "lateral_force_ratio": active_ratio < GATES["lateral_force_ratio"],
        "impact_ori_deg": ori_deg < GATES["impact_ori_deg"],
        "midair_self_collision": midair_max_n < GATES["midair_force_n"],
    }

    result = {
        "swing_index": swing_idx,
        "t_start": t0,
        "t_end": t1,
        "duration_s": dur,
        "exit_reason": exit_reason,
        "target_offset_xy_mm": xy(vsub(nail_tgt, ref_nail)) * 1000.0,
        "early_xy_peak_mm": early_peak_mm,
        "full_xy_rms_mm": full_rms_mm,
        "full_xy_max_mm": full_max_mm,
        "downswing_xy_rms_mm": down_rms_mm,
        "qp_lag_xy_rms_mm": qp_rms_mm,
        "qp_lag_xy_max_mm": qp_max_mm,
        "arm_lag_xy_rms_mm": arm_rms_mm,
        "arm_lag_xy_max_mm": arm_max_mm,
        "dob_sat_pct": 100.0 * sat_cnt / max(1, i1 - i0 + 1),
        "cbf_active_ticks": cbf_cnt,
        "cbf_min_slack": None if cbf_cnt == 0 else cbf_min_slack,
        "top_joint_lag_deg": [
            {"joint": jn, "max_abs_deg": mx, "impact_deg": imp}
            for mx, jn, imp in joint_lag_top[:3]
        ],
        "impact": {
            "real_minus_true_nail_mm": [c * 1000.0 for c in real_vs_nail],
            "real_minus_true_nail_xy_mm": impact_real_xy_mm,
            "cmd_minus_true_nail_mm": [c * 1000.0 for c in cmd_vs_nail],
            "cmd_minus_true_nail_xy_mm": impact_cmd_xy_mm,
            "real_minus_cmd_mm": [c * 1000.0 for c in real_vs_cmd],
            "real_minus_nom_mm": [c * 1000.0 for c in real_vs_nom],
            "dco_mm": [c * 1000.0 for c in dco_i],
            "dob_int_mm": [c * 1000.0 for c in dio_i],
            "sag_comp_active": int(float(ri.get("sag_comp_active", 0))),
            "ori_err_deg": ori_deg,
            "v_cmd": list(vcmd_i),
            "v_nom": list(vnom_i),
        },
        "forces": {
            "midair_lh_max_n": midair_max_n,
            "peak_lh_dt_ms": pk_lh[0] * 1000.0,
            "peak_lh_n": list(pk_lh[1]),
            "peak_lh_xy_n": xy(pk_lh[1]),
            "peak_lh_ratio": lh_ratio,
            "peak_bertec_dt_ms": pk_bf[0] * 1000.0,
            "peak_bertec_n": list(pk_bf[1]),
            "peak_bertec_xy_n": xy(pk_bf[1]),
            "peak_bertec_ratio": bf_ratio,
        },
        "gates": gates_pass,
        "all_gates_pass": all(gates_pass.values()),
    }

    if include_timeline:
        tl = []
        last_t = -1.0
        for idx in range(i0, i1 + 1):
            r = rows[idx]
            dt_s = float(r["t"]) - t0
            t_rem = t1 - float(r["t"])
            step = 0.020 if t_rem <= 0.205 else 0.050
            if idx == i0 or idx == i1 or (dt_s - last_t >= step - 1e-4):
                last_t = dt_s
                nom = v3(r, "nominal_bspline_pos")
                ctrl = v3(r, "control_target_pos")
                cmd = v3(r, "Hammer tip position [m]")
                real = v3(r, "Hammer tip position real robot [m]")
                dco = v3(r, "dynamic_comp_offset")
                vnom = v3(r, "Hammer tip reference bezier velocity [m/s]")
                tl.append(
                    {
                        "t_el": dt_s,
                        "t_rem": t_rem,
                        "sag": int(float(r.get("sag_comp_active", 0))),
                        "real_nom": vsub(real, nom),
                        "real_cmd": vsub(real, cmd),
                        "dco": dco,
                        "cmd_ctrl_xy_mm": xy(vsub(cmd, ctrl)) * 1000.0,
                        "vz_nom": vnom[2],
                    }
                )
        result["timeline"] = tl

    return result


def print_swing_report(log_name, res):
    imp = res["impact"]
    frc = res["forces"]
    g = res["gates"]
    mark = lambda ok: "PASS" if ok else "FAIL"

    print(
        f"\n--- Swing #{res['swing_index']} ({log_name}): "
        f"t=[{res['t_start']:.3f}, {res['t_end']:.3f}]s (dur={res['duration_s']:.3f}s), "
        f"exit='{res['exit_reason']}', tgt_offset_xy={res['target_offset_xy_mm']:.2f} mm ---"
    )
    print("  SWING TRACKING (realRobot vs nominal B-spline):")
    print(f"    Early-swing (<=200ms) XY peak : {res['early_xy_peak_mm']:6.2f} mm  (gate < {GATES['early_xy_peak_mm']:.1f} mm) [{mark(g['early_xy_peak'])}]")
    print(f"    Full-swing XY RMS / max       : {res['full_xy_rms_mm']:6.2f} / {res['full_xy_max_mm']:6.2f} mm  (gate RMS < {GATES['full_xy_rms_mm']:.1f} mm) [{mark(g['full_xy_rms'])}]")
    print(f"    Downswing (vz<-0.05) XY RMS   : {res['downswing_xy_rms_mm']:6.2f} mm")
    print("  LAG DECOMPOSITION:")
    print(f"    QP lag (cmd - ctrl) XY RMS/max: {res['qp_lag_xy_rms_mm']:6.2f} / {res['qp_lag_xy_max_mm']:6.2f} mm")
    print(f"    Arm lag (real - cmd) XY RMS/max:{res['arm_lag_xy_rms_mm']:6.2f} / {res['arm_lag_xy_max_mm']:6.2f} mm")
    if res["top_joint_lag_deg"]:
        jstr = ", ".join(
            f"j{j['joint']}: max={j['max_abs_deg']:.2f} deg (imp={j['impact_deg']:+.2f} deg)"
            for j in res["top_joint_lag_deg"]
        )
        print(f"    Top |qIn - qOut| joints       : {jstr}")
    slack_str = "n/a" if res["cbf_min_slack"] is None else f"{res['cbf_min_slack']:.3f}"
    print(f"    DOB sat: {res['dob_sat_pct']:.1f}% | CBF active ticks: {res['cbf_active_ticks']} (min_slack={slack_str})")
    print("  AT IMPACT (last swing tick):")
    rn = [c / 1000.0 for c in imp["real_minus_true_nail_mm"]]
    cn = [c / 1000.0 for c in imp["cmd_minus_true_nail_mm"]]
    rc = [c / 1000.0 for c in imp["real_minus_cmd_mm"]]
    dco = [c / 1000.0 for c in imp["dco_mm"]]
    dio = [c / 1000.0 for c in imp["dob_int_mm"]]
    print(f"    REAL - true_nail (PRIMARY)    : {fmt_mm(rn)}  (gate < {GATES['impact_real_nail_xy_mm']:.1f} mm) [{mark(g['impact_real_xy'])}]")
    print(f"    cmd  - true_nail (model only) : {fmt_mm(cn)}  <-- DO NOT OPTIMIZE")
    print(f"    REAL - cmd (physical lag)     : {fmt_mm(rc)}")
    print(f"    dynamic_comp_offset           : {fmt_mm(dco)}  dob_int=({dio[0]*1000:+.1f},{dio[1]*1000:+.1f},{dio[2]*1000:+.1f}) mm  sag_active={imp['sag_comp_active']}")
    print(f"    ori_err                       : {imp['ori_err_deg']:6.2f} deg  (gate < {GATES['impact_ori_deg']:.1f} deg) [{mark(g['impact_ori_deg'])}]")
    print("  FORCES:")
    print(f"    Mid-air max LH force          : {frc['midair_lh_max_n']:6.1f} N  (gate < {GATES['midair_force_n']:.0f} N) [{mark(g['midair_self_collision'])}]")
    pl = frc["peak_lh_n"]
    print(f"    Peak LH  (dt={frc['peak_lh_dt_ms']:+5.1f}ms) : F=({pl[0]:+6.1f},{pl[1]:+6.1f},{pl[2]:+6.1f}) N  |Fxy|={frc['peak_lh_xy_n']:5.1f} N  ratio={frc['peak_lh_ratio']:.2f}")
    pb = frc["peak_bertec_n"]
    if frc["peak_bertec_ratio"] is not None:
        print(f"    Peak Brt (dt={frc['peak_bertec_dt_ms']:+5.1f}ms) : F=({pb[0]:+6.1f},{pb[1]:+6.1f},{pb[2]:+6.1f}) N  |Fxy|={frc['peak_bertec_xy_n']:5.1f} N  ratio={frc['peak_bertec_ratio']:.2f}  (gate < {GATES['lateral_force_ratio']:.2f}) [{mark(g['lateral_force_ratio'])}]")
    else:
        print(f"    Peak Brt                      : (not connected / < 1 N) -> using LH ratio={frc['peak_lh_ratio']:.2f} (gate < {GATES['lateral_force_ratio']:.2f}) [{mark(g['lateral_force_ratio'])}]")
    print(f"  OVERALL VERDICT: {'ALL GATES PASS' if res['all_gates_pass'] else 'FAIL'}")

    if "timeline" in res:
        print("\n  SWING TIMELINE (every ~50ms, every ~20ms in final 200ms):")
        print(f"    {'t_el':>5s} {'t_rem':>6s} {'sag':>3s} | {'real-nom (x,y,z) mm':>24s} {'xy':>5s} | {'real-cmd (x,y,z) mm':>24s} | {'dco (x,y,z) mm':>22s} | {'cmd-ctrl':>8s} | {'vz_nom':>6s}")
        for row in res["timeline"]:
            rn = row["real_nom"]
            rc = row["real_cmd"]
            dco = row["dco"]
            print(
                f"    {row['t_el']:5.3f} {row['t_rem']:6.3f} {row['sag']:3d} | "
                f"({rn[0]*1000:+6.1f},{rn[1]*1000:+6.1f},{rn[2]*1000:+6.1f}) {xy(rn)*1000:5.1f} | "
                f"({rc[0]*1000:+6.1f},{rc[1]*1000:+6.1f},{rc[2]*1000:+6.1f}) | "
                f"({dco[0]*1000:+5.1f},{dco[1]*1000:+5.1f},{dco[2]*1000:+5.1f}) | "
                f"{row['cmd_ctrl_xy_mm']:5.2f} mm | {row['vz_nom']:+6.2f}"
            )


def main():
    ap = argparse.ArgumentParser(description="Analyze HammeringTask_Torque .bin logs on realRobot() metrics.")
    ap.add_argument("logs", nargs="+", type=Path, help="One or more mc_rtc .bin log files")
    ap.add_argument("--timeline", action="store_true", help="Print sampled swing timeline")
    ap.add_argument("--json", action="store_true", help="Output JSON instead of human-readable report")
    ap.add_argument("--swing", type=int, default=None, help="Analyze only 1-based swing index N")
    args = ap.parse_args()

    all_reports = []
    for log_path in args.logs:
        if not log_path.exists():
            print(f"ERROR: file not found: {log_path}", file=sys.stderr)
            sys.exit(2)
        rows = extract_rows(log_path)
        swings = find_swings(rows)
        swing_results = []
        for idx, (i0, i1) in enumerate(swings, start=1):
            if args.swing is not None and idx != args.swing:
                continue
            swing_results.append(analyze_swing(rows, i0, i1, idx, include_timeline=args.timeline))
        all_reports.append({"log": str(log_path), "name": log_path.name, "swings": swing_results})

    if args.json:
        print(json.dumps(all_reports, indent=2))
        return

    for rep in all_reports:
        print("=" * 98)
        print(f"LOG: {rep['name']} ({len(rep['swings'])} swing(s))")
        print("=" * 98)
        if not rep["swings"]:
            print("  No Hammer::Swing segments found.")
        for s in rep["swings"]:
            print_swing_report(rep["name"], s)

    # Compact comparison table when >1 swing total
    flat = [(rep["name"], s) for rep in all_reports for s in rep["swings"]]
    if len(flat) > 1:
        print("\n" + "=" * 98)
        print("COMPARISON SUMMARY (ALL VALUES ON realRobot() IN mm / deg / ratio)")
        print("=" * 98)
        print(f"{'Log / Swing':<44s} | {'Early':>6s} | {'RMS':>5s} | {'QPmax':>6s} | {'ImpXY':>6s} | {'CmdXY':>6s} | {'LatR':>5s} | {'Verdict':<6s}")
        for name, s in flat:
            label = f"{name[-23:]} #S{s['swing_index']}"
            frc = s["forces"]
            lat_r = frc["peak_bertec_ratio"] if frc["peak_bertec_ratio"] is not None else frc["peak_lh_ratio"]
            print(
                f"{label:<44s} | {s['early_xy_peak_mm']:5.2f} | {s['full_xy_rms_mm']:5.2f} | "
                f"{s['qp_lag_xy_max_mm']:6.2f} | {s['impact']['real_minus_true_nail_xy_mm']:6.2f} | "
                f"{s['impact']['cmd_minus_true_nail_xy_mm']:6.2f} | {lat_r:5.2f} | "
                f"{'PASS' if s['all_gates_pass'] else 'FAIL':<6s}"
            )


if __name__ == "__main__":
    main()
