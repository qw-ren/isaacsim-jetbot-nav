#!/usr/bin/env python3
"""Describe native seed-paired pilots without simulator truth or ROS publication.

Requires Python 3 + numpy, scipy, matplotlib, Pillow and PyYAML. Input CASE files are
read-only; figures and a machine-readable evidence audit go to --out.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_json(path, default=None):
    if not path.exists():
        return default
    return json.loads(path.read_text())


def load_lines(path, warnings):
    if not path.exists():
        warnings.append("Missing " + path.name)
        return []
    rows = []
    for index, line in enumerate(path.read_text().splitlines(), 1):
        if not line.strip():
            continue
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError as exc:
            warnings.append(f"{path.name}:{index}: {exc.msg}")
    return rows


def valid_number(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def finite_xy(row):
    return (isinstance(row.get("xy"), list) and len(row["xy"]) >= 2
            and all(valid_number(x) for x in row["xy"][:2]))


def artifact_digest(case):
    names = ["CASE.json", "SEEDED_SCENE_PROVENANCE.json", "SEEDED_LAYOUT.json",
             "NAVIGATION_RESULT.json", "GATE_RESULT.json", "RUNNER_RESULT.json",
             "navigation_feedback.jsonl", "navigation_paths.jsonl", "gate_states.jsonl",
             "PPO_NATIVE_CANDIDATE_STATUS.json", "MUX_TIMING.jsonl", "STOPLOSS_NOTE.json"]
    return {name: {"bytes": (case / name).stat().st_size,
                   "sha256": sha256(case / name)}
            for name in names if (case / name).is_file()}


def goal_prior_audit(config, metadata, image):
    """Reject only clear geometric invalidity, not small raster-boundary noise."""
    if metadata is None or image is None:
        return {"checked": False, "clearly_invalid": None, "goals": [],
                "reason": "Prior metadata/image unavailable"}
    ox, oy, yaw = metadata["origin"]
    if abs(yaw) > 1e-8:
        return {"checked": False, "clearly_invalid": None, "goals": [],
                "reason": "Rotated prior unsupported"}
    res = float(metadata["resolution"])
    # map_server definition: p=(255-image)/255 unless negate; unknown is not free.
    probability = image / 255. if metadata.get("negate", 0) else (255. - image) / 255.
    free = probability < metadata.get("free_thresh", .196)
    distance = distance_transform_edt(free) * res
    navigation = config.get("navigation", {})
    overrides = navigation.get("parameter_overrides", {})
    radius = overrides.get("global_costmap/global_costmap/ros__parameters/robot_radius",
                           config.get("motion_limits", {}).get("footprint_radius_m", .34))
    h, w = image.shape
    rows = []
    for index, goal in enumerate(navigation.get("goals", [])):
        x, y = goal[:2]
        col, row = int(math.floor((x - ox) / res)), h - 1 - int(math.floor((y - oy) / res))
        within = 0 <= col < w and 0 <= row < h
        clearance = float(distance[row, col]) if within else None
        is_free = bool(free[row, col]) if within else False
        # Grid-centre EDT is approximate: require more than one diagonal cell
        # of deficiency before declaring footprint clearance clearly invalid.
        deficit = within and clearance + math.sqrt(2) * res < float(radius)
        invalid = not within or not is_free or deficit
        rows.append({"index": index, "goal": goal, "inside_prior": within,
                     "pixel_value": int(image[row, col]) if within else None,
                     "free_cell": is_free, "distance_to_nonfree_cell_m_approx": clearance,
                     "robot_radius_m": radius, "clearly_invalid": bool(invalid),
                     "reason": "outside prior" if not within else "nonfree prior cell" if not is_free
                     else "clearance below footprint even allowing one diagonal cell" if deficit
                     else "no obvious prior-geometry invalidity; native path still required"})
    return {"checked": True, "clearly_invalid": any(r["clearly_invalid"] for r in rows),
            "goals": rows, "scope": "Prior geometry audit only; no assertion of current full-path feasibility"}


def read_case(path, failure_notes=None):
    warnings = []
    config = load_json(path / "CASE.json", {})
    navigation = config.get("navigation", {})
    provenance = load_json(path / "SEEDED_SCENE_PROVENANCE.json", {})
    layout = load_json(path / "SEEDED_LAYOUT.json", {})
    seed = provenance.get("seed", navigation.get("capture_seed"))
    source = navigation.get("extensions", {}).get("control_source", "unknown")
    label = "Raw PPO" if source == "ppo" else "DWB" if source == "nav2" else source
    entry = navigation.get("ppo_candidate", {}).get("entry", "")
    if source == "ppo" and "preview" in entry:
        label = "PPO + speed preview"
        warnings.append("PPO entry contains preview; do not call this the raw policy")
    nav = load_json(path / "NAVIGATION_RESULT.json")
    gate_result = load_json(path / "GATE_RESULT.json")
    runner_result = load_json(path / "RUNNER_RESULT.json")
    ppo_status = load_json(path / "PPO_NATIVE_CANDIDATE_STATUS.json")
    stoploss_note = load_json(path / "STOPLOSS_NOTE.json")
    for name, value in [("SEEDED_SCENE_PROVENANCE.json", provenance),
                        ("SEEDED_LAYOUT.json", layout),
                        ("NAVIGATION_RESULT.json", nav),
                        ("GATE_RESULT.json", gate_result),
                        ("RUNNER_RESULT.json", runner_result)]:
        if not value:
            warnings.append("Missing/empty " + name)
    if source == "ppo" and ppo_status is None:
        warnings.append("Missing PPO_NATIVE_CANDIDATE_STATUS.json")
    trace = load_lines(path / "navigation_feedback.jsonl", warnings)
    trace = [row for row in trace if finite_xy(row)]
    gates = load_lines(path / "gate_states.jsonl", warnings)
    mux = load_lines(path / "MUX_TIMING.jsonl", warnings)
    paths = load_lines(path / "navigation_paths.jsonl", warnings)
    nav = nav or {}
    sim_gates = [g for g in gates if valid_number(g.get("sim"))]
    armed = [g for g in sim_gates if g.get("armed")]
    enabled = [g for g in armed if g.get("reason") == "ENABLED"]
    t0 = armed[0]["sim"] if armed else None
    active = [g for g in sim_gates if t0 is not None and g["sim"] >= t0]
    final_gate = nav.get("gate") or {}
    t_end = final_gate.get("sim")
    native_terminal_stamp_recorded = valid_number(t_end)
    if not valid_number(t_end):
        t_end = active[-1]["sim"] if active else None
    # Keep post-fault and endpoint-convergence intervals visible; do not select
    # only the fast moving portion of a run.
    if valid_number(t_end):
        active = [g for g in active if g["sim"] <= t_end + 1e-8]
    xy = np.asarray([r["xy"][:2] for r in trace], dtype=float).reshape((-1, 2))
    trace_length = float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()) if len(xy) else None
    stamps = [r.get("stamp") for r in trace if valid_number(r.get("stamp"))]
    reversals = sum(b < a for a, b in zip(stamps, stamps[1:]))
    faults = [g for g in sim_gates if g.get("fault")]
    fault_names = sorted({str(g["fault"]) for g in faults})
    if gate_result and gate_result.get("fault"):
        fault_names = sorted(set(fault_names + [str(gate_result["fault"])]))
    linear = [(g["sim"], g.get("output", [None])[0]) for g in active
              if isinstance(g.get("output"), list) and len(g["output"]) >= 2
              and valid_number(g["output"][0])]
    outputs = [v for _, v in linear]
    # JSON/result booleans are authoritative, not closeness to the goal alone.
    observed_success = (nav.get("navigation_succeeded") is True
                        and nav.get("native_status") == 4)
    verified_pass = (observed_success and nav.get("passed") is True
                     and gate_result is not None
                     and gate_result.get("fault") is None
                     and gate_result.get("runtime_error") is None
                     and not fault_names)
    outcome = "passed" if verified_pass else "not passed" if nav else "incomplete"
    metadata = None
    image = None
    image_path = None
    map_yaml = path / "map/map.yaml"
    if map_yaml.exists():
        metadata = yaml.safe_load(map_yaml.read_text())
        image_path = map_yaml.parent / Path(metadata["image"]).name
        if image_path.exists():
            image = np.asarray(Image.open(image_path).convert("L"))
        else:
            warnings.append("Missing prior image " + image_path.name)
    else:
        warnings.append("Missing map/map.yaml")
    actual_map_sha = sha256(image_path) if image_path and image_path.exists() else None
    if actual_map_sha and actual_map_sha != provenance.get("planning_map_sha256"):
        warnings.append("Prior image SHA does not match recorded provenance")
    if provenance.get("planning_prior_includes_generated_obstacles") is not False:
        warnings.append("Static obstacles are not proved absent from planning prior")
    if provenance.get("actual_navigation_truth_input") is not False:
        warnings.append("Estimated navigation feedback is not confirmed by provenance")
    if reversals:
        warnings.append(f"Navigation feedback has {reversals} decreasing stamps")
    goal_audit = goal_prior_audit(config, metadata, image)
    exclusions = list(failure_notes or [])
    if goal_audit["clearly_invalid"]:
        exclusions.append("Configured target is clearly invalid in the actual planning prior; not a policy-performance failure")
    if not goal_audit["checked"]:
        exclusions.append("Configured target could not be checked against actual prior")
    if exclusions:
        outcome = "excluded: configuration/data issue"
    summary = {
        "case": path.name, "case_directory": str(path), "seed": seed,
        "variant": label, "control_source": source, "outcome": outcome,
        "navigation_succeeded": nav.get("navigation_succeeded"),
        "native_status": nav.get("native_status"),
        "reported_passed": nav.get("passed"),
        "estimated_goal_error_m": nav.get("estimated_goal_error_m"),
        "estimated_trace_length_m_including_localization_jitter": trace_length,
        "enable_sim_stamp": t0, "terminal_sim_stamp": t_end,
        "terminal_stamp_source": "native navigation result gate snapshot" if native_terminal_stamp_recorded
            else "last recorded gate sample; controlled-stop observation end, not an arrival time",
        "enable_to_terminal_sim_s_including_endpoint_convergence":
            t_end - t0 if valid_number(t0) and valid_number(t_end) else None,
        "gate_fault_names": fault_names,
        "gate_output_linear_peak_m_s": max(outputs) if outputs else None,
        "gate_output_zero_fraction_by_sample":
            sum(abs(v) < 1e-9 for v in outputs) / len(outputs) if outputs else None,
        "enabled_gate_samples": len(enabled), "active_gate_samples": len(active),
        "estimated_trace_samples": len(trace),
        "gate_reason_samples": dict(Counter(str(g.get("reason")) for g in active)),
        "mux_fault_samples": dict(Counter(str(m["fault"]) for m in mux if m.get("fault"))),
        "ppo_final_status": ppo_status, "gate_final_result": gate_result,
        "runner_final_result": runner_result,
        "navigation_error": nav.get("error"),
        "controlled_stop_note": stoploss_note,
        "goal_prior_audit": goal_audit,
        "comparison_eligible": not exclusions,
        "failure_notes": exclusions,
        "goals": navigation.get("goals"),
        "layout_hash": provenance.get("layout_hash"),
        "planning_map_sha256_recorded": provenance.get("planning_map_sha256"),
        "planning_map_sha256_actual": actual_map_sha,
        "seed_paint_prior": provenance.get("planning_prior_includes_generated_obstacles"),
        "asset_parts": provenance.get("placement_parts", []),
        "generated_object_count": layout.get("object_count", len(layout.get("objects", []))),
        "generated_counts_by_class": layout.get("counts_by_class"),
        "warnings": warnings, "input_evidence": artifact_digest(path),
    }
    return dict(path=path, config=config, nav=nav, provenance=provenance,
                layout=layout, trace=trace, xy=xy, gates=active,
                paths=paths, map_metadata=metadata, image=image, summary=summary)


def canonical_parts(run):
    return sorted([[p.get("path", "").split("/")[-1],
                    [round(float(x), 7) for x in p.get("min", [])],
                    [round(float(x), 7) for x in p.get("max", [])]]
                   for p in run["provenance"].get("placement_parts", [])])


def pair_audit(runs):
    checks = {}
    checks["exactly_two_variants_raw_ppo_and_dwb"] = (
        len(runs) == 2 and {r["summary"]["variant"] for r in runs} == {"Raw PPO", "DWB"})
    values = lambda f: [f(r) for r in runs]
    def same(name, fn, nonempty=True):
        result = values(fn)
        checks[name] = bool(result and (not nonempty or all(x is not None and x != [] and x != {} for x in result))
                            and all(x == result[0] for x in result[1:]))
    same("same_seed", lambda r: r["summary"]["seed"])
    same("same_layout_hash", lambda r: r["provenance"].get("layout_hash"))
    same("same_actual_asset_aabbs", canonical_parts)
    same("same_actual_prior_image_sha256", lambda r: r["summary"]["planning_map_sha256_actual"])
    same("same_prior_frame_resolution_origin", lambda r:
         {k: r["map_metadata"].get(k) for k in ("resolution", "origin", "negate", "occupied_thresh", "free_thresh")}
         if r["map_metadata"] else None)
    same("same_route_goals", lambda r: r["config"].get("navigation", {}).get("goals"))
    same("same_motion_limits", lambda r: r["config"].get("motion_limits"))
    same("same_robot_variant", lambda r: r["config"].get("robot_variant"))
    checks["neither_prior_contains_generated_obstacles"] = all(
        r["provenance"].get("planning_prior_includes_generated_obstacles") is False for r in runs)
    checks["all_report_estimated_feedback_without_truth"] = all(
        r["provenance"].get("actual_navigation_truth_input") is False and r["nav"].get("truth_input") is False
        for r in runs)
    checks["all_recorded_prior_hashes_match_actual"] = all(
        r["summary"]["planning_map_sha256_actual"] is not None
        and r["summary"]["planning_map_sha256_actual"] == r["provenance"].get("planning_map_sha256")
        for r in runs)
    checks["all_runs_have_valid_configuration_and_no_exclusion_notes"] = all(
        r["summary"]["comparison_eligible"] for r in runs)
    return {"checks": checks, "pair_invariants_verified": all(checks.values()),
            "failed_or_missing_checks": [k for k, v in checks.items() if not v],
            "scope": "Same-seed descriptive pilots. Newly placed static assets are excluded from the prior; this is not a test of a global planner already knowing their positions. Matching startup layout/route does not imply an incomplete run encountered the same obstacles."}


def prior_image(ax, run):
    meta, image = run["map_metadata"], run["image"]
    if meta is None or image is None:
        return
    ox, oy, yaw = meta["origin"]
    if abs(yaw) > 1e-8:
        raise ValueError("Rotated map origin is not supported; refusing a misleading overlay")
    h, w = image.shape
    resolution = meta["resolution"]
    ax.imshow(image, cmap="gray", vmin=0, vmax=255, origin="upper",
              extent=[ox, ox + w * resolution, oy, oy + h * resolution], alpha=.55)


def asset_patches(ax, run):
    objects = {o["id"]: o for o in run["layout"].get("objects", [])}
    used = set()
    for part in run["provenance"].get("placement_parts", []):
        name = part.get("path", "").split("/")[-1]
        obj = objects.get(name, {})
        kind = obj.get("kind", "?")
        color = "#c83d37" if kind == "B" else "#ad8636"
        label = "Static B closure" if kind == "B" else "Static A assets"
        lo, hi = part["min"], part["max"]
        ax.add_patch(Rectangle(lo[:2], hi[0] - lo[0], hi[1] - lo[1],
                               facecolor=color, edgecolor="white", linewidth=.35,
                               alpha=.8, label=label if kind not in used else None, zorder=3))
        used.add(kind)


def make_plot(seed, runs, audit, out):
    fig = plt.figure(figsize=(15, 6.3))
    gs = fig.add_gridspec(1, 3, width_ratios=[1, 1.05, 1.25])
    context, detail, speed = [fig.add_subplot(gs[0, i]) for i in range(3)]
    first = runs[0]
    all_xy = [r["xy"] for r in runs if len(r["xy"])]
    goals = first["config"].get("navigation", {}).get("goals", [])
    points = np.concatenate(all_xy + [np.asarray(goals)[:, :2]]) if all_xy and goals else np.concatenate(all_xy) if all_xy else np.asarray([[0., 6.]])
    low, high = points.min(axis=0) - 2.5, points.max(axis=0) + 2.5
    for ax in (context, detail):
        prior_image(ax, first)
        asset_patches(ax, first)
        for i, run in enumerate(runs):
            color = "#e67c24" if run["summary"]["control_source"] == "ppo" else "#2274a5"
            xy = run["xy"]
            display_outcome = "excluded (invalid goal)" if run["summary"]["outcome"].startswith("excluded") else run["summary"]["outcome"]
            label = f"{run['summary']['variant']}: {display_outcome}"
            if len(xy):
                ax.plot(xy[:, 0], xy[:, 1], color=color, lw=2, label=label, zorder=4)
                marker = "o" if run["summary"]["outcome"] == "passed" else "x"
                ax.plot(*xy[-1], marker=marker, ms=7, color=color, zorder=5)
            else:
                ax.plot([], [], color=color, label=label + " (no trace)")
        if goals:
            ax.plot(goals[-1][0], goals[-1][1], "*", color="#ce2222", ms=13, label="Goal", zorder=5)
        ax.set_aspect("equal")
        ax.set_xlabel("Prior-map x (m)")
        ax.set_ylabel("Prior-map y (m)")
        ax.grid(alpha=.14)
    context.set_title("Seeded actual asset layout")
    detail.set_title("Estimated trajectories, same seed")
    detail.set_xlim(low[0], high[0])
    detail.set_ylim(low[1], high[1])
    context.legend(fontsize=7, loc="lower right")
    detail.legend(fontsize=7, loc="best")
    for run in runs:
        color = "#e67c24" if run["summary"]["control_source"] == "ppo" else "#2274a5"
        t0 = run["summary"]["enable_sim_stamp"]
        samples = [(g["sim"] - t0, g["output"][0]) for g in run["gates"]
                   if valid_number(t0) and isinstance(g.get("output"), list)
                   and len(g["output"]) >= 2 and valid_number(g["output"][0])]
        if samples:
            speed.plot(*zip(*samples), color=color, lw=1.5, label=run["summary"]["variant"])
        stoploss = run["summary"].get("controlled_stop_note") or {}
        window = stoploss.get("simulation_window_s")
        if window and valid_number(t0) and len(window) == 2:
            speed.axvspan(window[0] - t0, window[1] - t0, color=color, alpha=.09,
                         label="PPO observed blind_hold window")
        for g in run["gates"]:
            if valid_number(t0) and g.get("fault"):
                speed.axvline(g["sim"] - t0, color=color, ls=":", alpha=.7)
                break
    speed.set(title="Command after unchanged safety gate", xlabel="Simulation seconds after enable", ylabel="Linear speed (m/s)")
    speed.grid(alpha=.2)
    if speed.lines:
        speed.legend(fontsize=8)
    else:
        speed.set_xticks([])
        speed.set_yticks([])
        speed.text(.5, .5, "No active gate command record\nConfiguration excluded from policy comparison",
                   transform=speed.transAxes, ha="center", va="center", fontsize=10)
    metrics = []
    for r in runs:
        s = r["summary"]
        error = s["estimated_goal_error_m"]
        duration = s["enable_to_terminal_sim_s_including_endpoint_convergence"]
        status_text = f"native status {s['native_status']}; " if s['native_status'] is not None else "no arrival; "
        time_text = (f"enable-to-arrival {duration:.1f} s" if s["outcome"] == "passed"
                     else f"observed before stop {duration:.1f} s") if valid_number(duration) else "timing unavailable"
        metrics.append(f"{s['variant']}: {s['outcome']}; {status_text}"
                       + (f"estimated endpoint {error * 100:.1f} cm; " if valid_number(error) else "")
                       + time_text)
    check = "Pair invariants verified" if audit["pair_invariants_verified"] else "Pair audit incomplete/mismatched; see JSON"
    fig.suptitle(f"Seed {seed} | startup static warehouse assets absent from prior | {check}", fontsize=12)
    fig.text(.02, .055, "\n".join(metrics), fontsize=9)
    fig.text(.02, .013, "One pilot per variant; time includes endpoint convergence. Estimated path includes localization jitter. No collision count or statistical superiority inferred.", fontsize=8, color="#555555")
    fig.subplots_adjust(top=.88, bottom=.22, left=.055, right=.98, wspace=.32)
    prefix = out / f"SEED_{seed}_PAIR"
    fig.savefig(str(prefix) + ".png", dpi=220)
    fig.savefig(str(prefix) + ".svg")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case-root", type=Path, help="Recursively discover directories containing SEEDED_SCENE_PROVENANCE.json")
    parser.add_argument("--case", action="append", type=Path, default=[], help="Explicit CASE directory; repeatable")
    parser.add_argument("--seed", action="append", type=int, help="Optional seed selection; repeatable")
    parser.add_argument("--failure-note", action="append", default=[], metavar="CASE=NOTE",
                        help="Preserve a known configuration/data exclusion reason; repeatable")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    failure_notes = defaultdict(list)
    for item in args.failure_note:
        if "=" not in item:
            parser.error("--failure-note must be CASE=NOTE")
        name, note = item.split("=", 1)
        failure_notes[name].append(note)
    paths = set(p.resolve() for p in args.case)
    if args.case_root:
        paths.update(p.parent.resolve() for p in args.case_root.rglob("SEEDED_SCENE_PROVENANCE.json"))
    if not paths:
        parser.error("No CASE directories found; supply --case-root or --case")
    args.out.mkdir(parents=True, exist_ok=True)
    groups = defaultdict(list)
    for path in sorted(paths):
        run = read_case(path, failure_notes[path.name])
        if args.seed and run["summary"]["seed"] not in args.seed:
            continue
        groups[run["summary"]["seed"]].append(run)
    if not groups:
        parser.error("No CASEs match selected seeds")
    report = {"schema": "jetbot.seed_pair_pilot.v1", "analysis_inputs": "estimated navigation feedback; retained gate commands; actual asset AABBs",
              "prohibited_inferences": ["statistical policy superiority", "zero collisions from gate status", "PhysX truth used as policy input"], "pairs": []}
    for seed, runs in sorted(groups.items(), key=lambda x: str(x[0])):
        runs.sort(key=lambda r: (r["summary"]["control_source"] != "ppo", r["path"].name))
        audit = pair_audit(runs)
        pair = {"seed": seed, "audit": audit, "trials": [r["summary"] for r in runs]}
        (args.out / f"SEED_{seed}_PAIR.json").write_text(json.dumps(pair, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
        make_plot(seed, runs, audit, args.out)
        report["pairs"].append(pair)
    (args.out / "SEED_PAIR_SUMMARY.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    print(json.dumps({"out": str(args.out), "seeds": list(groups), "pair_checks": {str(p["seed"]): p["audit"]["pair_invariants_verified"] for p in report["pairs"]}}, ensure_ascii=False))


if __name__ == "__main__":
    main()
