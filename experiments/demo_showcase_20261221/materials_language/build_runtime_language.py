#!/usr/bin/env python3
"""Render only actual semantic-manager task files, without ROS or inference.

Usage (after real artifacts have been collected):
  /usr/bin/python3 build_runtime_language.py --case /path/to/demo_semantic_phrases_20261222_01

Default requires all eight previews plus the real execution artifact.  Explicit
--allow-partial keeps missing items visible as NOT_COLLECTED; no old offline
probe is read or substituted.  This script never publishes a robot command.
"""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

from build_materials import (HERE, BG, INK, MUTED, BLUE, GREEN, ORANGE,
                             box, canvas, save)
import matplotlib.pyplot as plt

EXPECTED_CASE = "demo_semantic_phrases_20261222_01"
PREVIEWS = [
    ("preview_near_colloquial", "最近 · 口语表达", "nearest_euclidean"),
    ("preview_near_paperbox", "最近 · 纸箱同义词", "nearest_euclidean"),
    ("preview_far_polite", "最远 · 礼貌表达", "farthest_euclidean"),
    ("preview_ambiguous", "无最近 / 最远条件", None),
    ("preview_negative", "否定，不导航", None),
    ("preview_unsupported", "不支持的目标类别", None),
    ("preview_reference", "未建立的货架排号", None),
    ("preview_far_heap", "最远 · 箱堆表达", "farthest_euclidean"),
]
EXECUTE = "execute_far_heap"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def same_goal(left, right):
    return (isinstance(left, list) and isinstance(right, list) and
            len(left) == len(right) == 3 and
            all(number(a) and number(b) and abs(a-b) <= 1e-5
                for a, b in zip(left, right)))


def source_record(path, case):
    return {"path": str(path.relative_to(case)), "bytes": path.stat().st_size,
            "sha256": sha(path)}


def summarize(task_id, task, path, case):
    if task is None:
        return {"task_id": task_id, "collected": False,
                "manager_state": "NOT_COLLECTED", "preview_path_verified": False,
                "execution_verified": False}
    request = task.get("request", {})
    grounding = task.get("grounding", {})
    selected = task.get("selected_object", {})
    goal = task.get("goal")
    selected_id = selected.get("object_id")
    candidates = task.get("approach_audit", [])
    accepted = [a for a in candidates
                if a.get("object_id") == selected_id and "rejected" not in a
                and number(a.get("path_length_m"))]
    chosen_accepted = [a for a in accepted if same_goal(a.get("goal"), goal)]
    costmap = case / f"query_costmap_{task_id}.json"
    costmap_record = None
    costmap_frame = None
    if costmap.exists():
        grid = json.loads(costmap.read_text())
        costmap_frame = grid.get("frame_id")
        costmap_record = source_record(costmap, case)
    planned_path = task.get("planned_path", [])
    geometry_checks = (
        grounding.get("state") == "SELECTED" and selected_id is not None and
        selected_id == grounding.get("object_id") and bool(chosen_accepted) and
        costmap_frame == "map" and isinstance(planned_path, list) and
        len(planned_path) >= 2 and number(task.get("path_length_m"))
    )
    state = task.get("state", "STATE_MISSING")
    gate = task.get("gate_at_result")
    gate_fault_known = isinstance(gate, dict) and "fault" in gate
    gate_fault = gate.get("fault") if isinstance(gate, dict) else None
    preview_verified = (request.get("dry_run") is True and
                        state == "DRY_RUN_COMPLETE" and geometry_checks and
                        task.get("disarmed") is True)
    execution_verified = (
        request.get("dry_run", False) is False and state == "SUCCEEDED" and
        task.get("native_status") == 4 and task.get("passed") is True and
        task.get("disarmed") is True and gate_fault_known and gate_fault is None
        and geometry_checks)
    return dict(task_id=task_id, collected=True, text=request.get("text"),
        request_dry_run=request.get("dry_run", False),
        preview_task_id=request.get("preview_task_id"), manager_state=state,
        grounding_state=grounding.get("state"),
        grounding_object_id=grounding.get("object_id"), selected_object_id=selected_id,
        slots=grounding.get("slots"), goal=goal,
        path_length_m=task.get("path_length_m"), planned_path_points=len(planned_path),
        accepted_approach_count=len(accepted), chosen_approach_accepted=bool(chosen_accepted),
        costmap_frame_id=costmap_frame, costmap_source=costmap_record,
        preview_path_verified=bool(preview_verified), execution_verified=bool(execution_verified),
        passed_field=task.get("passed"), native_status=task.get("native_status"),
        disarmed=task.get("disarmed"), gate_fault_known=gate_fault_known,
        gate_fault=gate_fault, final_estimated_goal_error_m=task.get("final_estimated_goal_error_m"),
        final_estimated_yaw_error_rad=task.get("final_estimated_yaw_error_rad"),
        error=task.get("error"), reason=task.get("reason"),
        source=source_record(path, case))


def short_id(row):
    key = row.get("grounding_object_id")
    return key.rsplit(":", 1)[-1] if key else "—"


def draw(summary):
    fig, ax = canvas("换一种说法，完成同一条导航闭环", "真实语义管理器实测｜持久化视觉区域地图 → 当前代价图 / 原生路径检查 → 一次性执行")
    rows = summary["previews"]
    completed = sum(r["preview_path_verified"] for r in rows)
    no_target = sum(r.get("collected") and r.get("grounding_object_id") is None for r in rows)
    execution = summary["execution"]
    for x, title, text, color in [
        (.8, "语言理解与区域选择", f"{len([r for r in rows if r['collected']])} / 8 条实测请求", BLUE),
        (5.87, "代价图与原生路径", f"{completed} 条路径预览完成", GREEN),
        (10.94, "边界请求保留状态", f"{no_target} 条未派发目标", ORANGE),
    ]:
        box(ax, (x, 6.54), 4.25, .78, color="white")
        ax.text(x+.15, 7.04, title, color=color, fontsize=11, weight="bold")
        ax.text(x+.15, 6.73, text, color=INK, fontsize=12)
    box(ax, (.8, 2.00), 14.4, 4.22, color="white")
    column_x = [1.0, 3.45, 8.35, 11.7, 13.3]
    for x, text in zip(column_x, ["输入类别", "本轮原话", "管理器最终状态", "目标区域", "路径预览"]):
        ax.text(x, 5.85, text, fontsize=11, color=MUTED, weight="bold")
    for i, (row, (_, label, _)) in enumerate(zip(rows, PREVIEWS)):
        y = 5.37 - i*.43
        if i % 2 == 0:
            ax.add_patch(plt.Rectangle((.9, y-.15), 14.18, .39,
                         facecolor="#f5f8fa", edgecolor="none"))
        state = row["manager_state"]
        success = row["preview_path_verified"]
        color = GREEN if success else ORANGE
        text = row.get("text") or "未采集"
        if len(text)>24:
            text = text[:23]+"…"
        ax.text(column_x[0], y, label, color=INK, fontsize=10, va="center")
        ax.text(column_x[1], y, text, color=INK, fontsize=10.5, va="center")
        ax.text(column_x[2], y, state, color=color, fontsize=9.5, va="center")
        ax.text(column_x[3], y, short_id(row), color=INK, fontsize=10.5, va="center")
        path_text = f"{row['path_length_m']:.2f} m" if success else (
            "未完成" if row.get("grounding_object_id") else "未派发")
        ax.text(column_x[4], y, path_text, color=color, fontsize=10.5, va="center")
    good = execution["execution_verified"]
    box(ax, (.8, .93), 14.4, .73,
        color="#e0f1ec" if good else "#fff1e4")
    title = "实时执行完成" if good else "实时执行状态"
    ax.text(1.0, 1.32, title, color=GREEN if good else ORANGE,
            fontsize=13, weight="bold", va="center")
    ax.text(3.45, 1.32, execution.get("text") or "尚未采集", fontsize=11, color=INK, va="center")
    ax.text(8.35, 1.32, execution["manager_state"], fontsize=12,
            color=GREEN if good else ORANGE, va="center")
    error = execution.get("final_estimated_goal_error_m")
    error_text = f"估计到点误差 {100*error:.2f} cm" if number(error) else "无到点误差证据"
    ax.text(11.7, 1.32, error_text, fontsize=10.5, color=INK, va="center")
    ax.text(.85, .53, "预览 DRY_RUN_COMPLETE 不驱动机器人；SUCCEEDED 单独要求 Nav2=4、安全门无故障且结束停用。到点误差来自估计定位。", fontsize=9.5, color=MUTED)
    ax.text(.85, .19, f"CASE：{summary['case_id']}｜缺项 / 未通过保留原状态；本图不使用先前 18 条离线语言样例替代实测。", fontsize=9, color=MUTED)
    save(fig, "RUNTIME_LANGUAGE_RESULTS")


def manifest():
    files = [dict(path=p.name, bytes=p.stat().st_size, sha256=sha(p))
             for p in sorted(HERE.iterdir()) if p.is_file() and p.name != "MANIFEST.json"]
    previous = json.loads((HERE/"MANIFEST.json").read_text()) if (HERE/"MANIFEST.json").exists() else {}
    (HERE/"MANIFEST.json").write_text(json.dumps(dict(schema_version=1,
        source_sha256=previous.get("source_sha256"), files=files), ensure_ascii=False, indent=2)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", type=Path, required=True)
    parser.add_argument("--expected-case", default=EXPECTED_CASE)
    parser.add_argument("--allow-partial", action="store_true")
    parser.add_argument("--output", type=Path, help="Separate each real CASE result, preserving failed runs")
    args = parser.parse_args()
    global HERE
    if args.output:
        import build_materials
        HERE = args.output.resolve(); HERE.mkdir(parents=True, exist_ok=True)
        build_materials.HERE = HERE
    case = args.case.resolve()
    if not case.is_dir() or case.name != args.expected_case:
        parser.error("Case directory missing or not the explicitly expected case ID")
    tasks_dir = case/"semantic_tasks"
    if not tasks_dir.is_dir():
        parser.error("The real semantic_tasks directory is missing")
    requested = [r[0] for r in PREVIEWS]+[EXECUTE]
    actual = {}
    for path in sorted(tasks_dir.glob("*.json")):
        if not path.resolve().is_relative_to(case):
            raise ValueError("Task artifact escaped expected case")
        task = json.loads(path.read_text())
        task_id = task.get("request", {}).get("task_id")
        if task_id in requested:
            if task_id in actual:
                raise ValueError(f"Duplicate artifact for task ID {task_id}")
            actual[task_id] = (task, path)
    missing = [name for name in requested if name not in actual]
    if missing and not args.allow_partial:
        parser.error("Real task artifacts not yet available: "+", ".join(missing))
    previews=[]
    for task_id, label, expected_selection in PREVIEWS:
        task, path = actual.get(task_id, (None, None))
        row = summarize(task_id, task, path, case)
        row.update(label=label, expected_selection=expected_selection)
        observed_slots=row.get("slots") or {}
        row["selection_matches_expected"]=(expected_selection is None or
            observed_slots.get("selection")==expected_selection)
        if task is not None and task.get("request", {}).get("dry_run") is not True:
            raise ValueError(f"Expected a non-driving preview for {task_id}")
        previews.append(row)
    execution = summarize(EXECUTE, *actual.get(EXECUTE, (None, None)), case)
    groups = {}
    for selection in ("nearest_euclidean", "farthest_euclidean"):
        rows = [r for r in previews if r.get("expected_selection")==selection]
        ids = sorted({r.get("grounding_object_id") for r in rows if r.get("grounding_object_id")})
        groups[selection] = dict(expected_requests=len(rows),
            collected_requests=sum(r["collected"] for r in rows),
            selected_ids=ids, all_selected_same_region=(len(ids)==1 and
                all(r.get("grounding_state")=="SELECTED" and
                    r["selection_matches_expected"] for r in rows)),
            all_preview_paths_verified=all(r["preview_path_verified"] for r in rows))
    preview = next(r for r in previews if r["task_id"] == "preview_far_heap")
    linked = (execution.get("preview_task_id")=="preview_far_heap" and
              execution.get("grounding_object_id") is not None and
              execution.get("grounding_object_id")==preview.get("grounding_object_id"))
    summary = dict(schema_version=1, case_id=case.name, source="actual semantic-manager artifacts",
        offline_probe_substituted=False, missing_task_ids=missing,
        previews=previews, execution=execution, groups=groups,
        far_heap_preview_to_execution_same_region=linked,
        full_far_heap_chain_verified=(linked and preview["preview_path_verified"] and
                                      execution["execution_verified"]),
        caveats=["Preview passed=false is the manager default; inspect DRY_RUN_COMPLETE plus real audit/path instead",
                 "Selected region identity does not certify physical single-box identity",
                 "Final goal error is estimated localization convergence, not truth localization accuracy",
                 "A bounded native simulation example set is not statistical language generalization"])
    case_json=case/"CASE.json"
    if case_json.exists():
        summary["case_source"] = source_record(case_json, case)
    (HERE/"RUNTIME_LANGUAGE_RESULTS.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2)+"\n")
    draw(summary)
    manifest()
    print(json.dumps(dict(case_id=case.name, actual_task_count=len(actual),
        missing_task_ids=missing, state_counts=dict(Counter(r["manager_state"] for r in previews)),
        execution_state=execution["manager_state"],
        full_far_heap_chain_verified=summary["full_far_heap_chain_verified"]),ensure_ascii=False,indent=2))


if __name__=="__main__":
    main()
