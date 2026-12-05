#!/usr/bin/env python3
"""Audit an interval of the independent Gazebo WearerAudit CSV (simulation time)."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path


SIDES = ("right", "left")
LIMITS = {
    "minimum_forward_mean_m_s": 0.08,
    "maximum_lateral_span_m": 0.18,
    "minimum_hip_height_m": 0.65,
    "maximum_torso_tilt_deg": 22.0,
    "maximum_sole_penetration_m": 0.015,
    "minimum_swing_clearance_m": 0.02,
    "minimum_clearance_episode_s": 0.05,
    "minimum_any_floor_contact_fraction": 0.90,
    "maximum_flight_s": 0.15,
    "minimum_single_support_fraction_each": 0.08,
    "minimum_single_support_episode_s": 0.10,
    "minimum_alternations": 4,
    "maximum_median_stance_slip_m_s": 0.04,
    "maximum_p95_stance_slip_m_s": 0.20,
    "maximum_data_gap_s": 0.035,
    "minimum_mean_ground_load_bodyweights_if_audited": 0.50,
    "minimum_each_shoulder_peak_to_peak_deg": 15.0,
    "maximum_antiphase_shoulder_correlation": -0.7,
}


def episodes(rows, states):
    """Run lengths on actual sample timestamps, using left-constant intervals."""
    result = []
    for a, b, state in zip(rows, rows[1:], states):
        start, end = a["sim_s"], b["sim_s"]
        if result and result[-1][0] == state:
            result[-1][2] = end
        else:
            result.append([state, start, end])
    return result


def quantile(values, fraction):
    if not values:
        return None
    values = sorted(values)
    index = (len(values) - 1) * fraction
    low = math.floor(index)
    high = math.ceil(index)
    return values[low] + (index - low) * (values[high] - values[low])


def read_control(path):
    with path.open(encoding="utf-8", newline="") as stream:
        keys = ("sim_s", "assist_fy_N", "assist_fz_N", "j_shoulder_r_q_rad", "j_shoulder_l_q_rad")
        records = [{k: float(row[k]) for k in keys if k in row}
                   for row in csv.DictReader(stream) if None not in row.values()]
    if any(not math.isfinite(v) for row in records for v in row.values()):
        raise ValueError("Non-finite force, shoulder angle or timestamp in controller log")
    if any(b["sim_s"] <= a["sim_s"] for a,b in zip(records,records[1:])):
        raise ValueError("Controller log timestamps must be strictly increasing")
    return records


def shoulder_motion(selected):
    """Zero-lag Pearson correlation on synchronized, measured joint angles."""
    values = {}
    for side, key in (("right","j_shoulder_r_q_rad"), ("left","j_shoulder_l_q_rad")):
        if key not in selected[0]:
            return {"available": False, "reason": "No measured shoulder angles in this recording"}
        values[side] = [math.degrees(row[key]) for row in selected]
    report = {"available": True, "samples": len(selected),
              "interval_s": [selected[0]["sim_s"], selected[-1]["sim_s"]]}
    centered = {}
    for side, angles in values.items():
        lowest, highest = min(angles), max(angles)
        report[side] = {"minimum_deg": lowest, "maximum_deg": highest,
                        "peak_to_peak_deg": highest-lowest}
        mean = sum(angles)/len(angles)
        centered[side] = [a-mean for a in angles]
    right, left = centered["right"], centered["left"]
    denominator = math.sqrt(sum(q*q for q in right)*sum(q*q for q in left))
    correlation = sum(a*b for a,b in zip(right,left))/denominator if denominator > 0 else None
    report["zero_lag_pearson_r"] = None if correlation is None else min(1.0, max(-1.0, correlation))
    return report


def estimate_ground_load(rows, control):
    """Mass-weighted COM over nine links, including the two articulated arms."""
    if len(rows) < 5:
        raise ValueError("Insufficient motion samples for momentum balance")
    forces = [(r["sim_s"], r["assist_fz_N"]) for r in control]
    begin, end = rows[1]["sim_s"], rows[-2]["sim_s"]
    if not forces or forces[0][0] > begin or forces[-1][0] < end:
        raise ValueError("Pelvis assistance log does not cover the motion interval")
    t = [point[0] for point in forces]

    def interpolate(instant):
        i = min(max(1, bisect.bisect_left(t, instant)), len(t)-1)
        t0, f0 = forces[i-1]
        t1, f1 = forces[i]
        return f0 + (f1-f0)*(instant-t0)/(t1-t0)

    curve = [(begin, interpolate(begin)), *(p for p in forces if begin < p[0] < end),
             (end, interpolate(end))]
    if max(b[0]-a[0] for a,b in zip(curve,curve[1:])) > 0.05:
        raise ValueError("Missing assistance samples within momentum balance interval")
    mean_assist = sum((t1-t0)*(f1+f0)/2 for (t0,f0),(t1,f1) in zip(curve,curve[1:]))/(end-begin)
    v0 = (rows[2]["com_z_m"] - rows[0]["com_z_m"]) / (rows[2]["sim_s"] - rows[0]["sim_s"])
    v1 = (rows[-1]["com_z_m"] - rows[-3]["com_z_m"]) / (rows[-1]["sim_s"] - rows[-3]["sim_s"])
    mass = rows[0]["total_mass_kg"]
    gravity = 9.81  # configured in level_walk.world
    ground = mass * (gravity + (v1-v0)/(end-begin)) - mean_assist
    return {"method": "Vertical momentum balance for the combined mass of all model links, including "
                      "both upper limbs. The estimate includes ground loads on every body collider. "
                      "Attribution to the two feet requires independent confirmation that all non-foot "
                      "colliders remained clear. The sole sensors alone cannot establish this, especially "
                      "during falls. COM velocities at the endpoints use central differences.",
            "scope": "all_ground_contacts",
            "interval_s": [begin,end], "human_exoskeleton_mass_kg": mass,
            "mean_assist_upward_N": mean_assist, "mean_ground_upward_N": ground,
            "mean_ground_bodyweights": ground/(mass*gravity)}


def audit(path, start, duration, control_path=None):
    if start < 0 or duration <= 0:
        raise ValueError("start must be nonnegative and duration positive")
    with path.open(encoding="utf-8", newline="") as stream:
        rows = []
        for entry in csv.DictReader(stream):
            if not entry or None in entry.values():
                continue  # A live writer may not yet have finished its latest line.
            sample = {k: float(v) for k, v in entry.items()}
            if start - 1e-8 <= sample["sim_s"] <= start + duration + 1e-8:
                rows.append(sample)
    if len(rows) < 2:
        raise ValueError("No complete samples in requested simulation-time interval")
    times = [r["sim_s"] for r in rows]
    gaps = [b-a for a, b in zip(times, times[1:])]
    if min(gaps) <= 0:
        raise ValueError("Repeated or reversed simulation time in measurement window")
    for row in rows:
        for name, value in row.items():
            if name.endswith("contact_slip_m_s") and math.isnan(value):
                continue
            if not math.isfinite(value):
                raise ValueError(f"Non-finite data in {name} at {row['sim_s']} s")
        for side in SIDES:
            if row[f"{side}_contact"] not in (0, 1):
                raise ValueError(f"Invalid contact indicator for {side}")
    elapsed = times[-1] - times[0]
    distance = rows[-1]["pelvis_y_m"] - rows[0]["pelvis_y_m"]
    x = [r["pelvis_x_m"] for r in rows]
    m = {
        "samples": len(rows), "sim_start_s": times[0], "sim_end_s": times[-1],
        "max_sample_gap_s": max(gaps), "forward_distance_m": distance,
        "mean_forward_speed_m_s": distance/elapsed,
        "lateral_span_m": max(x)-min(x),
        "min_hip_height_m": min(r["pelvis_z_m"] for r in rows),
        "max_torso_tilt_deg": math.degrees(max(r["torso_tilt_rad"] for r in rows)),
    }
    limits = LIMITS
    checks = {
        "full_window_sampled": (times[0] - start <= 0.025 and
                                start + duration - times[-1] <= 0.025 and
                                max(gaps) <= limits["maximum_data_gap_s"]),
        "forward_progress": m["mean_forward_speed_m_s"] >= limits["minimum_forward_mean_m_s"],
        "lateral_span": m["lateral_span_m"] <= limits["maximum_lateral_span_m"],
        "upright_height": m["min_hip_height_m"] >= limits["minimum_hip_height_m"],
        "upright_torso": m["max_torso_tilt_deg"] <= limits["maximum_torso_tilt_deg"],
    }
    foot_states = []
    for r in rows:
        on_right, on_left = bool(r["right_contact"]), bool(r["left_contact"])
        foot_states.append(("double" if on_left else "right") if on_right else
                           ("left" if on_left else "flight"))
    bouts = episodes(rows, foot_states)
    state_time = {key: sum(b-a for state, a, b in bouts if state == key)
                  for key in ("right", "left", "double", "flight")}
    m["support_fraction"] = {key: val/elapsed for key, val in state_time.items()}
    m["max_flight_s"] = max((b-a for state, a, b in bouts if state == "flight"), default=0)
    checks["floor_contact_coverage"] = (1 - m["support_fraction"]["flight"] >=
                                        limits["minimum_any_floor_contact_fraction"])
    checks["flight_duration"] = m["max_flight_s"] <= limits["maximum_flight_s"]
    confirmed = []
    for side, a, b in bouts:
        if side in SIDES and b-a >= limits["minimum_single_support_episode_s"]:
            if not confirmed or side != confirmed[-1]["side"]:
                confirmed.append({"side": side, "start_s": a, "end_s": b})
    m["single_support_sequence"] = confirmed
    m["alternations"] = max(0, len(confirmed)-1)
    checks["alternating_support"] = m["alternations"] >= limits["minimum_alternations"]
    m["feet"] = {}
    for side in SIDES:
        slip = [r[f"{side}_contact_slip_m_s"] for r in rows if r[f"{side}_contact"] and
                math.isfinite(r[f"{side}_contact_slip_m_s"])]
        heights = [r[f"{side}_sole_lowest_z_m"] for r in rows]
        air_heights = [h for r,h in zip(rows,heights) if not r[f"{side}_contact"]]
        clear = [not r[f"{side}_contact"] and h >= limits["minimum_swing_clearance_m"]
                 for r,h in zip(rows,heights)]
        clearance_time = max((b-a for good,a,b in episodes(rows, clear) if good), default=0)
        foot = {"max_measured_swing_clearance_m": max(air_heights, default=0),
                "max_penetration_m": max(0, -min(heights)),
                "longest_clearance_episode_s": clearance_time,
                "stance_slip_median_m_s": quantile(slip, .50),
                "stance_slip_p95_m_s": quantile(slip, .95),
                "stance_slip_samples": len(slip)}
        m["feet"][side] = foot
        checks[f"{side}_swing"] = clearance_time >= limits["minimum_clearance_episode_s"]
        checks[f"{side}_single_support"] = (m["support_fraction"][side] >=
                                             limits["minimum_single_support_fraction_each"])
        checks[f"{side}_penetration"] = foot["max_penetration_m"] <= limits["maximum_sole_penetration_m"]
        checks[f"{side}_slip"] = bool(slip and foot["stance_slip_median_m_s"] <=
                                      limits["maximum_median_stance_slip_m_s"] and
                                      foot["stance_slip_p95_m_s"] <= limits["maximum_p95_stance_slip_m_s"])
    if control_path is not None:
        control = read_control(control_path)
        selected = [r for r in control if times[0]-1e-8 <= r["sim_s"] <= times[-1]+1e-8]
        if (len(selected) < 2 or selected[0]["sim_s"]-times[0] > 0.025 or
                times[-1]-selected[-1]["sim_s"] > 0.025):
            raise ValueError("Controller log does not span the requested motion window")
        m["max_abs_forward_assist_N"] = max(abs(r["assist_fy_N"]) for r in selected)
        shoulders = shoulder_motion(selected)
        m["shoulder_swing"] = shoulders
        checks["bilateral_antiphase_arm_swing"] = bool(shoulders["available"] and
            all(shoulders[s]["peak_to_peak_deg"] > limits["minimum_each_shoulder_peak_to_peak_deg"]
                for s in SIDES) and shoulders["zero_lag_pearson_r"] is not None and
            shoulders["zero_lag_pearson_r"] < limits["maximum_antiphase_shoulder_correlation"])
        load = estimate_ground_load(rows, control)
        m["ground_load_estimate"] = load
        checks["majority_load_on_ground"] = (
            load["mean_ground_bodyweights"] >= limits["minimum_mean_ground_load_bodyweights_if_audited"])
    return {"passed": all(checks.values()), "checks": checks, "metrics": m, "limits": limits,
            "source": path.name, "window_requested_s": [start, start+duration],
            "method": "Gazebo simulation time; true contact pairs of each shoe sole with the ground. "
                      "Sole height derives from the lowest of eight measured collision-box corners. "
                      "Slip is horizontal material-point speed at the contact patch over consecutive "
                      "contact samples. Support fractions use simulation-time intervals. "
                      "Floor contacts alone do not give ground reaction force."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--start", type=float, default=4.0, help="first simulation second")
    parser.add_argument("--duration", type=float, default=8.0, help="analysis length in simulation seconds")
    parser.add_argument("--control", type=Path, help="synchronized controller force CSV for mean ground load")
    parser.add_argument("--output", "--json", "-o", type=Path, help="write the JSON report here")
    args = parser.parse_args()
    try:
        report = audit(args.csv, args.start, args.duration, args.control)
    except (OSError, ValueError, KeyError) as exc:
        report = {"passed": False, "error": str(exc)}
    text = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(text+"\n", encoding="utf-8")
    print(text)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
