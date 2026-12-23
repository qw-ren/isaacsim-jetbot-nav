#!/usr/bin/env python3
"""Build presentation artifacts from recorded model outputs; no inference or ROS.

Reproduce with /usr/bin/python3 build_materials.py.  The source JSON is copied
verbatim.  Figures describe this bounded probe rather than general accuracy.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shutil
import statistics

os.environ.setdefault("MPLCONFIGDIR", "/tmp/jetbot-language-matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / "LANGUAGE_PROBE.json"
if not SOURCE.exists():
    SOURCE = HERE / "LANGUAGE_PROBE.json"
BG = "#f4f7fa"
INK = "#18354a"
MUTED = "#5b6b79"
BLUE = "#126c96"
GREEN = "#087f78"
ORANGE = "#b75c1c"
FONT = next((p for p in [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
] if Path(p).exists()), None)
if not FONT:
    raise RuntimeError("A Chinese font is required; install nothing and supply an existing font path")
font_manager.fontManager.addfont(FONT)
plt.rcParams.update({"font.family": font_manager.FontProperties(fname=FONT).get_name(),
                     "svg.fonttype": "path", "svg.hashsalt": "jetbot-language-20261221",
                     "axes.unicode_minus": False})


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def canvas(title, subtitle):
    fig = plt.figure(figsize=(16, 9), facecolor=BG)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 16)
    ax.set_ylim(0, 9)
    ax.axis("off")
    ax.text(.7, 8.43, title, fontsize=25, color=INK, weight="bold", va="center")
    ax.text(.7, 7.91, subtitle, fontsize=12, color=MUTED, va="center")
    return fig, ax


def box(ax, xy, width, height, text=None, color="white", edge="none", text_color=INK, size=12):
    ax.add_patch(FancyBboxPatch(xy, width, height,
                 boxstyle="round,pad=0.06,rounding_size=0.12", facecolor=color,
                 edgecolor=edge, linewidth=1.3))
    if text:
        ax.text(xy[0]+width/2, xy[1]+height/2, text, ha="center", va="center",
                color=text_color, fontsize=size, linespacing=1.6)


def arrow(ax, start, end, color=MUTED, dash=False):
    ax.add_patch(FancyArrowPatch(start, end, arrowstyle="-|>", mutation_scale=15,
                color=color, linewidth=1.7, linestyle="--" if dash else "-"))


def save(fig, stem):
    for ext in ("png", "svg"):
        kwargs={"metadata":{"Date":None}} if ext=="svg" else {}
        fig.savefig(HERE / f"{stem}.{ext}", dpi=200, facecolor=fig.get_facecolor(), **kwargs)
    plt.close(fig)


def equivalence(data, summary):
    fig, ax = canvas("不同说法，导航到同一个语义区域", "已有中文小模型 × 已保存视觉语义地图｜本轮为离线语言与目标选择检查")
    for x, group, title, target, color in [
        (.75, "nearest", "最近的箱堆", "区域 0083", GREEN),
        (8.2, "farthest", "最远的箱堆", "区域 0029", BLUE),
    ]:
        box(ax, (x, 2.92), 7.05, 4.38)
        ax.text(x+.25, 6.93, title, color=color, fontsize=18, weight="bold")
        box(ax, (x+4.77, 6.59), 1.92, .51, target, color=color, text_color="white", size=13)
        queries=[r for r in data["results"] if r["expected_group"] == group]
        for n, row in enumerate(queries):
            y=6.16-n*.46
            ax.text(x+.28, y, row["text"], color=INK, fontsize=13, va="center")
            ax.text(x+6.7, y, "一致", color=color, fontsize=11, va="center", ha="right")
    ax.text(.85, 2.47, "信息不足或不支持的请求：保留明确状态，不自动派发导航", color=INK, fontsize=14, weight="bold")
    rejects=[r for r in data["results"] if r["expected_group"] not in ("nearest", "farthest")]
    labels={"ambiguous":"需明确目标", "negative":"否定，不导航", "unsupported":"不支持叉车类别", "reference":"尚无货架排号关联"}
    for n, row in enumerate(rejects):
        x=.8+n*3.83
        box(ax, (x, 1.12), 3.61, 1.04, color="#fff1e4")
        ax.text(x+.15, 1.88, row["text"], fontsize=11, color=INK, va="center")
        ax.text(x+.15, 1.43, labels[row["expected_group"]], fontsize=11, color=ORANGE, va="center")
    ax.text(.8, .65, "7 种最近表达 / 7 种最远表达，在本批样例中分别选择相同区域；不代表任意语言的泛化成功率。", fontsize=11, color=MUTED)
    ax.text(.8, .28, "地图含 29 个已确认视觉区域，非独立物体真值计数；距离按当前机器人到已测可见表面点计算。", fontsize=10, color=MUTED)
    save(fig, "LANGUAGE_EQUIVALENCE")


def pipeline(data, summary):
    fig, ax = canvas("从一句话到可导航的语义目标", "模型负责理解表达；真实视觉区域负责目标落地；路径可达性与执行分别验收")
    nodes=[(.8, "中文表达", "“带我去最近的箱子”"),
           (4.58, "已有中文小模型", "预训练编码器 + 已训练意图头"),
           (8.36, "语义槽位", "箱子 / 最近 / 导航意图"),
           (12.14, "地图目标选择", "按已测表面点欧氏距离排序")]
    for x,title,detail in nodes:
        box(ax, (x, 5.87), 3.08, 1.23, color="white", edge="#d7e2ea")
        ax.text(x+1.54, 6.66, title, ha="center", fontsize=15, color=INK, weight="bold")
        ax.text(x+1.54, 6.18, detail, ha="center", fontsize=10, color=MUTED)
    for x in (3.95,7.73,11.51):
        arrow(ax, (x, 6.48), (x+.52, 6.48), color=BLUE)
    box(ax, (8.36, 4.12), 3.08, 1.13, "持久化视觉语义地图\n29 个确认区域 / 本轮只读", color="#e2eeef", text_color=GREEN, size=12)
    arrow(ax, (11.45,4.68), (13.62,5.78), GREEN)
    evidence=[(.8, GREEN, "本轮离线已检查", "SELECTED → 区域 0083 / 0029", "14 条近 / 远表达一致；4 条非选择状态"),
              (5.85, BLUE, "路径预览：独立证据", "候选观察点 → 代价图 → 全路径检查", "语言 SELECTED 不等于目标点可达"),
              (10.90, BLUE, "实时执行：独立证据", "Nav2 → mux → 安全速度门 → 底盘", "本轮语言探针未发布导航或执行器命令")]
    for x,color,title,middle,bottom in evidence:
        box(ax, (x, 1.35), 4.34, 1.92, color="white", edge="#d7e2ea")
        ax.text(x+.18, 2.86, title, fontsize=15, color=color, weight="bold")
        ax.text(x+.18, 2.29, middle, fontsize=10, color=INK)
        ax.text(x+.18, 1.76, bottom, fontsize=9.3, color=MUTED)
    arrow(ax, (5.23,2.32), (5.75,2.32), dash=True)
    arrow(ax, (10.28,2.32), (10.80,2.32), dash=True)
    ax.plot([15.28,15.6,15.6,2.97],[6.48,6.48,3.60,3.60],color=GREEN,linewidth=1.7)
    arrow(ax, (2.97,3.60), (2.97,3.34), color=GREEN)
    ax.text(.85, .76, "拒绝误派发：多箱但无选择条件 → AMBIGUOUS；否定 / 不支持类别 → NOT_FOUND；排号未建立 → REFERENCE_NOT_FOUND。", fontsize=10, color=MUTED)
    ax.text(.85, .32, "该探针只复用了部署小模型与已保存地图；未新增建图、路径预览或实时到达验证。", fontsize=11, color=INK)
    save(fig, "LANGUAGE_PIPELINE")


def main():
    data=json.loads(SOURCE.read_text())
    assert data["actual_navigation"] is False
    assert len(data["results"]) == 18
    groups={}
    for group in ("nearest", "farthest"):
        rows=[r for r in data["results"] if r["expected_group"]==group]
        assert len(rows)==7 and all(r["prediction"]["state"]=="SELECTED" for r in rows)
        ids=sorted(set(r["prediction"]["object_id"] for r in rows))
        assert len(ids)==1
        groups[group]={"examples":len(rows), "selected_object_ids":ids, "within_batch_consistent":True}
    rejected=[r for r in data["results"] if r["expected_group"] not in groups]
    assert len(rejected)==4 and all(r["prediction"]["object_id"] is None for r in rejected)
    warm=[r["latency_wall_ms"] for r in data["results"][1:]]
    summary={
        "source":"LANGUAGE_PROBE.json", "source_sha256":digest(SOURCE),
        "checkpoint_sha256":data["checkpoint_sha256"],
        "sample_count":18, "map_confirmed_regions":data["map_objects"],
        "robot_xy":data["robot_xy"], "threshold_confidence_margin":data["thresholds"],
        "model":"Existing Chinese pretrained encoder plus trained semantic-slot/intent heads",
        "target_selection":"Deterministic class filter and Euclidean sort to measured visible surface points; no independent box identity assumed",
        "groups":groups,
        "nonselected":[dict(text=r["text"],state=r["prediction"]["state"],
                            expected_group=r["expected_group"],object_id=None) for r in rejected],
        "latency_wall_ms":{"first_observed_query":data["results"][0]["latency_wall_ms"],
                           "remaining_queries":len(warm),"remaining_median":statistics.median(warm),
                           "remaining_min":min(warm),"remaining_max":max(warm),
                           "scope":"Observed sequential calls in this probe, not cold model loading or a throughput benchmark"},
        "evidence":{"offline_inference_and_map_selection":True,"new_path_preview":False,
                    "new_navigation_execution":False,"actuator_command_published":False},
        "limitations":["A bounded example set, not held-out generalization accuracy",
                       "29 regions are visual hypotheses, not a ground-truth count of individual boxes",
                       "Nearest/farthest uses Euclidean surface-point distance, not planned path distance",
                       "Shelf row identity not established; reference commands remain refused",
                       "Selection, safe path preview and executed arrival must be reported separately"]}
    (HERE/"LANGUAGE_SUMMARY.json").write_text(json.dumps(summary,ensure_ascii=False,indent=2)+"\n")
    if SOURCE.resolve() != (HERE/"LANGUAGE_PROBE.json").resolve():
        shutil.copyfile(SOURCE,HERE/"LANGUAGE_PROBE.json")
    equivalence(data,summary)
    pipeline(data,summary)
    state_cn={"SELECTED":"已选中", "AMBIGUOUS":"多目标歧义，未选中", "NOT_FOUND":"未派发目标", "REFERENCE_NOT_FOUND":"货架排号未建立，未选中"}
    lines=["# 中文小模型与语义目标选择：展示素材", "",
           "本目录由真实云端已部署模型的 `LANGUAGE_PROBE.json` 生成。采样时使用已保存的视觉区域地图、29 个确认区域、机器人估计位置 `[0, 6]`。本轮只做离线语言推理与地图目标选择，没有新增路径预览、导航执行或执行器命令。", "",
           "## 可用于 PPT 的结果表述", "",
           "已有中文预训练编码器配合已训练的语义槽位/意图头，理解“箱子、最近/最远、导航意图”等信息。当前 planar 路径随后按已测可见表面点的欧氏距离筛选/排序地图区域；不使用任意大语言模型生成目标，也不要求确定独立纸箱身份。", "",
           "本批 7 条最近表达均选择区域 `0083`，7 条最远表达均选择区域 `0029`。其余 4 条分别为目标歧义、否定、不支持类别与未建立排号关联，均没有派发目标。它是有界样例检查，不是泛化准确率或实时导航成功率。", "",
           "- `LANGUAGE_EQUIVALENCE.png/.svg`：同义表达与拒绝边界，一页 16:9。",
           "- `LANGUAGE_PIPELINE.png/.svg`：模型、视觉区域、路径和执行证据边界，一页 16:9。",
           "- `LANGUAGE_SUMMARY.json`：可复核数字、模型 SHA、源数据 SHA。", "",
           "## 18 条原始结果对照", "",
           "| 原话 | 样例组 | 模型/选择状态 | 区域 |", "|---|---|---|---|"]
    group_cn={"nearest":"最近", "farthest":"最远", "ambiguous":"歧义", "negative":"否定", "unsupported":"不支持类别", "reference":"货架排号引用"}
    for row in data["results"]:
        p=row["prediction"]; object_id=p["object_id"]
        target=object_id.rsplit(":",1)[-1] if object_id else "—"
        lines.append(f"| {row['text']} | {group_cn[row['expected_group']]} | `{p['state']}`：{state_cn[p['state']]} | {target} |")
    lines.extend(["", "## 数据和展示边界", "",
        "1. `SELECTED` 只表明语言选择了某个地图区域，不等于其观察点可达。安全候选点、代价图和原生路径检查属于后续路径预览；真正到达还需实际 Nav2 结果。",
        "2. 当前距离指标为机器人到已测可见表面点的平面欧氏距离；不是箱体中心距离，也不是全局规划路径长度。",
        "3. “29 个确认区域”不能写成“精确识别 29 个物体”。“区域 0083/0029”是地图中的区域标识，不是物理单箱身份。",
        "4. 未知货架排号没有通过 USD 标签补造；“去第二排货架旁边的箱子”保留 `REFERENCE_NOT_FOUND`。",
        f"5. 首条实测调用 {data['results'][0]['latency_wall_ms']:.1f} ms；其余 {len(warm)} 条中位数 {statistics.median(warm):.2f} ms。这里不包含模型加载，不是端到端导航延迟，也不是吞吐量基准。",
        "6. 该离线探针不发布 ROS topic，原始函数调用也未改写模型输出。",
        "", "## 重建和校验", "", "```bash", "# 笔记本；使用现有 Python、matplotlib 和中文字体，不联网、不运行机器人", "/usr/bin/python3 build_materials.py", "```", "",
        "脚本优先读取上级目录原始 `LANGUAGE_PROBE.json`；独立转交时自动读取本目录保留的同字节副本。`MANIFEST.json` 记录本目录所有交付文件的字节数与 SHA-256（清单自身除外）。SVG 字体转为矢量路径，PPT 使用无需额外安装字体。", ""])
    (HERE/"请先读_语言素材.md").write_text("\n".join(lines))
    files=[]
    for p in sorted(HERE.iterdir()):
        if p.is_file() and p.name!="MANIFEST.json":
            files.append(dict(path=p.name,bytes=p.stat().st_size,sha256=digest(p)))
    (HERE/"MANIFEST.json").write_text(json.dumps(dict(schema_version=1,
        source_sha256=digest(SOURCE),files=files),ensure_ascii=False,indent=2)+"\n")
    print(json.dumps(dict(output=str(HERE),files=len(files),summary=summary),ensure_ascii=False,indent=2))


if __name__=="__main__":
    main()
