#!/usr/bin/env python3
"""Render native DWB B evidence chronologically, without truth trajectories.

The MP4 is a historical log visualization, not a simulator screen recording.
Only /plan messages whose own published stamp is <= the displayed sim time
are visible. The final result has no exact stamp, so it appears only in a
separately labelled post-roll summary, never as an inferred live status.
"""
import argparse
from bisect import bisect_right
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import yaml

HERE = Path(__file__).resolve().parent
DEFAULT_CASE = Path('/home/liswnux/isaac-go2-ros2/data/cloud_warehouse/ppo_review_20261221/DWB_B_01/artifacts/ppo_native_Bdwb_20261221_01')
BG, PANEL = '#101c2c', '#19283b'
WHITE, MUTED, TEAL = '#eef4fc', '#a7b8cc', '#40d4ce'
PURPLE, RED, ORANGE = '#bca0ff', '#ff657c', '#ffad41'
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLD = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'


def read(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


class Renderer:
    def __init__(self, case):
        self.case = case
        self.paths = [p for p in read(case / 'navigation_paths.jsonl') if p['topic'] == '/plan']
        assert self.paths and all(p['frame'] == 'map' for p in self.paths)
        assert all(a['stamp'] <= b['stamp'] for a, b in zip(self.paths, self.paths[1:]))
        self.plan_stamps = [p['stamp'] for p in self.paths]
        self.event = read(case / 'obstacle_events.jsonl')[0]
        assert self.event['kind'] == 'B' and not self.event['truth_trigger']
        assert not self.event['robot_teleport'] and not self.event['map_rewrite']
        self.trigger = self.event['sim']
        self.alt = next(p for p in self.paths if p['stamp'] > self.trigger and min(v[0] for v in p['xy']) < -11)
        feedback = read(case / 'navigation_feedback.jsonl')
        assert all(a['stamp'] <= b['stamp'] for a, b in zip(feedback, feedback[1:]))
        # Collapse duplicate feedback stamps, keeping their final logged value.
        self.feedback = list({r['stamp']: r for r in feedback}.values())
        self.feedback_stamps = [r['stamp'] for r in self.feedback]
        self.start, self.end = self.paths[0]['stamp'], self.feedback[-1]['stamp']
        self.xy = np.array([r['xy'] for r in self.feedback])
        self.distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(self.xy, axis=0), axis=1))]
        self.nav = json.loads((case / 'NAVIGATION_RESULT.json').read_text())
        self.gate = json.loads((case / 'GATE_RESULT.json').read_text())
        assert self.nav['native_status'] == 4 and self.nav['truth_input'] is False
        assert self.gate['fault'] is None
        self.goal = self.nav['goal'][:2]
        self.fonts = {}
        self.base = self.make_base()

    def font(self, size, bold=False):
        key = (size, bold)
        if key not in self.fonts:
            self.fonts[key] = ImageFont.truetype(BOLD if bold else FONT, size)
        return self.fonts[key]

    def text(self, d, pos, value, size=20, color=WHITE, bold=False):
        d.text(pos, str(value), fill=color, font=self.font(size, bold))

    def world(self, point):
        xmin, xmax, ymin, ymax = self.bounds
        l, t, r, b = self.maprect
        return (round(l + (point[0] - xmin) / (xmax - xmin) * (r - l)),
                round(b - (point[1] - ymin) / (ymax - ymin) * (b - t)))

    def dashed(self, d, points, fill, width=2, dash=10, gap=7):
        # Dash spacing stays constant across segment boundaries.
        phase = 0.
        for a, b in zip(points, points[1:]):
            dx, dy = b[0]-a[0], b[1]-a[1]
            length = math.hypot(dx, dy)
            if length == 0:
                continue
            at = 0.
            while at < length:
                period = dash + gap
                within = phase % period
                step = min(length-at, (dash-within) if within < dash else (period-within))
                if step < 1e-8:
                    step = min(length-at, 1e-5)
                if within < dash:
                    d.line((a[0]+dx*at/length, a[1]+dy*at/length,
                            a[0]+dx*(at+step)/length, a[1]+dy*(at+step)/length), fill=fill, width=width)
                at += step
                phase += step

    def make_base(self):
        image = Image.new('RGB', (1600, 900), BG)
        d = ImageDraw.Draw(image)
        self.text(d, (42, 22), '通道突然封路 → 撤回转向 → 换通道到达', 36, bold=True)
        self.text(d, (44, 80), '原生 Nav2 / DWB  |  FAST-LIVO + AMCL 估计反馈  |  4× 仿真时间', 21, MUTED)
        d.rounded_rectangle((32, 128, 904, 786), 16, fill=PANEL)
        d.rounded_rectangle((926, 128, 1568, 786), 16, fill=PANEL)
        self.text(d, (58, 143), '先验底图与当时的规划 / 估计轨迹', 23, bold=True)
        self.bounds = (-15., 1.5, 4., 29.)
        h = 548
        w = round(h * 16.5 / 25)
        left, top = 270, 195
        self.maprect = (left, top, left+w, top+h)
        meta = yaml.safe_load((self.case / 'map/map.yaml').read_text())
        prior = Image.open(self.case / 'map' / Path(meta['image']).name).convert('RGB')
        ox, oy, _ = meta['origin']; res = meta['resolution']
        xmin, xmax, ymin, ymax = self.bounds
        crop = (round((xmin-ox)/res), round(prior.height-(ymax-oy)/res),
                round((xmax-ox)/res), round(prior.height-(ymin-oy)/res))
        mode = getattr(Image, 'Resampling', Image).NEAREST
        image.paste(prior.crop(crop).resize((w, h), mode), (left, top))
        for x in [-15, -10, -5, 0]:
            px, py = self.world((x, ymin))
            d.line((px, py, px, py+4), fill=MUTED)
            self.text(d, (px-15, py+6), x, 16, MUTED)
        for y in [5, 10, 15, 20, 25]:
            px, py = self.world((xmin, y))
            d.line((px-5, py, px, py), fill=MUTED)
            self.text(d, (px-37, py-12), y, 16, MUTED)
        self.text(d, (left+w+17, top+h+4), 'X (m)', 16, MUTED)
        self.text(d, (left-40, top-26), 'Y (m)', 16, MUTED)
        self.text(d, (58, 211), '图例', 21, bold=True)
        for i, (label, color) in enumerate([('初始全局路径', '#9299a4'), ('当前全局路径', PURPLE), ('估计运动轨迹', TEAL), ('触发后的资产', RED)]):
            y = 258 + i*48
            if i == 3:
                d.rectangle((60, y+7, 83, y+22), fill=color)
            else:
                d.line((60, y+14, 83, y+14), fill=color, width=4)
            self.text(d, (96, y), label, 18)
        self.text(d, (58, 473), '同一安全门', 19, MUTED)
        self.text(d, (58, 505), '保留原保护', 21, TEAL, bold=True)
        self.text(d, (58, 557), '原资产纸箱', 19, MUTED)
        self.text(d, (58, 589), '封住原通道', 21, RED, bold=True)
        self.text(d, (44, 823), '历史日志按时间回绘，非第三人称实录；紫色路径仅在真实发布后出现。红色目标为导航目标点。', 20, MUTED)
        self.text(d, (44, 856), '未使用真值轨迹；此片为 DWB 的 B 类测试，不能据此声称 PPO 已通过 B 类。', 19, MUTED)
        return image

    def render(self, t, summary=False):
        image = self.base.copy(); d = ImageDraw.Draw(image)
        plan_i = bisect_right(self.plan_stamps, t+1e-9)-1
        feedback_i = bisect_right(self.feedback_stamps, t+1e-9)-1
        assert plan_i >= 0 and feedback_i >= 0
        plan = self.paths[plan_i]; pose = self.feedback[feedback_i]
        assert plan['stamp'] <= t+1e-8 and pose['stamp'] <= t+1e-8
        initial = [self.world(p) for p in self.paths[0]['xy']]
        self.dashed(d, initial, '#9299a4', 2)
        current = [self.world(p) for p in plan['xy']]
        if len(current) >= 2:
            d.line(current, fill=PURPLE, width=3)
        points = [self.world(p) for p in self.xy[:feedback_i+1]]
        if len(points) >= 2:
            d.line(points, fill=TEAL, width=5)
        start = self.world(self.xy[0]); d.ellipse((start[0]-6, start[1]-6, start[0]+6, start[1]+6), fill='#78e69b', outline=WHITE, width=1)
        obstacle_visible = t >= self.trigger
        if obstacle_visible:
            for part in self.event['actual_parts']:
                a, b = self.world(part['min']), self.world(part['max'])
                box = (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]))
                d.rectangle(box, fill=RED, outline='#9b263f', width=1)
            p = self.world((-8.1, 16.))
            self.text(d, (p[0]+43, p[1]-13), 'B 封路', 18, RED, True)
        gx, gy = self.world(self.goal)
        d.ellipse((gx-11, gy-11, gx+11, gy+11), outline=RED, width=3)
        d.line((gx-17, gy, gx+17, gy), fill=RED, width=2)
        d.line((gx, gy-17, gx, gy+17), fill=RED, width=2)
        self.text(d, (gx+18, gy-16), '目标', 18, RED, True)
        px, py = points[-1]; yaw = pose['yaw']
        tri = [(px+12*math.cos(yaw), py-12*math.sin(yaw)),
               (px+9*math.cos(yaw+2.5), py-9*math.sin(yaw+2.5)),
               (px+9*math.cos(yaw-2.5), py-9*math.sin(yaw-2.5))]
        d.polygon(tri, fill='#08675f', outline='#ffffff', width=2)
        stage = 0 if t < self.trigger else (1 if t < self.alt['stamp'] else 2)
        if summary:
            stage = 3
        title = ['沿原通道行驶', '封路已发生，原路径受阻', '全局重规划，切换通道', '到达后：实验最终汇总'][stage]
        self.text(d, (952, 151), title, 28, [TEAL, RED, PURPLE, TEAL][stage], True)
        self.text(d, (954, 212), '当前仿真时刻', 19, MUTED)
        self.text(d, (954, 242), f'{t:.2f} s', 40, bold=True)
        self.text(d, (1240, 212), '已行驶估计路程', 19, MUTED)
        self.text(d, (1240, 242), f'{self.distance[feedback_i]:.1f} m', 40, TEAL, True)
        cards = [
            ('01', '正常行驶', f'起始全局路径 {self.start:.2f} s', 0),
            ('02', '纸箱资产封路', f'估计位置触发 {self.trigger:.2f} s', self.trigger),
            ('03', '发布替代通道路径', f'{self.alt["stamp"]:.2f} s  ·  事件后 {self.alt["stamp"]-self.trigger:.2f} s', self.alt['stamp']),
            ('04', '到达目标', '成功状态只在本段末尾汇总', math.inf),
        ]
        for i, (num, label, sub, stamp) in enumerate(cards):
            y = 325+i*84
            active = (t >= stamp) if i < 3 else summary
            fill = '#274544' if active else '#223145'
            d.rounded_rectangle((954, y, 1540, y+72), 10, fill=fill)
            self.text(d, (969, y+13), num, 25, TEAL if active else MUTED, True)
            self.text(d, (1024, y+5), label, 22, WHITE if active else MUTED, True)
            self.text(d, (1025, y+38), sub, 17, MUTED)
        if summary:
            self.text(d, (954, 680), '原生成功  |  安全门无故障', 25, TEAL, True)
            self.text(d, (954, 721), f'估计终点误差 {100*self.nav["estimated_goal_error_m"]:.2f} cm', 24, bold=True)
        else:
            self.text(d, (954, 682), f'当前全局路径 stamp: {plan["stamp"]:.3f} s', 20, MUTED)
            self.text(d, (954, 721), '展示估计反馈，不提前绘制未来路线', 20, MUTED)
        d.rounded_rectangle((44, 800, 1556, 806), 3, fill='#28394f')
        progress = max(0., min(1., (t-self.start)/(self.end-self.start)))
        d.rounded_rectangle((44, 800, max(49, round(44+1512*progress)), 806), 3, fill=TEAL)
        audit = dict(animation_stamp=t, displayed_plan_stamp=plan['stamp'], displayed_feedback_stamp=pose['stamp'],
                     obstacle_visible=obstacle_visible, obstacle_trigger_stamp=self.trigger,
                     alternate_route_visible=plan['stamp'] >= self.alt['stamp'], result_summary=summary,
                     final_result_exact_availability='unknown; summary-only post-roll', truth_trajectory_used=False)
        return image, audit


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--case', type=Path, default=DEFAULT_CASE)
    parser.add_argument('--out', type=Path, default=HERE/'generated')
    parser.add_argument('--fps', type=int, default=15)
    parser.add_argument('--speed', type=float, default=4.)
    args = parser.parse_args(); args.out.mkdir(exist_ok=True, parents=True)
    assert args.speed == 4., 'The video layout is explicitly labelled 4x.'
    r = Renderer(args.case)
    video = args.out/'DWB_B_REPLAN_HISTORY_4X.mp4'
    writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*'avc1'), args.fps, (1600, 900))
    assert writer.isOpened(), 'H.264 writer unavailable; do not silently change codec.'
    nframes = math.ceil((r.end-r.start)*args.fps/args.speed)+1
    times = np.linspace(r.start, r.end, nframes)
    audits = []
    for i, t in enumerate(times):
        image, audit = r.render(float(t))
        writer.write(cv2.cvtColor(np.array(image), cv2.COLOR_RGB2BGR))
        audits.append(dict(frame=i, playback_s=i/args.fps, **audit))
    summary, final_audit = r.render(r.end, summary=True)
    for _ in range(args.fps*3):
        writer.write(cv2.cvtColor(np.array(summary), cv2.COLOR_RGB2BGR))
        audits.append(dict(frame=len(audits), playback_s=len(audits)/args.fps, **final_audit))
    writer.release()
    stages = [(26., False, 'STAGE_01_NORMAL.png'),
              ((r.trigger+r.alt['stamp'])/2, False, 'STAGE_02_BLOCKED.png'),
              (75., False, 'STAGE_03_ALTERNATE_AISLE.png'),
              (r.end, True, 'STAGE_04_ARRIVED_SUMMARY.png')]
    for t, summary_flag, name in stages:
        image, audit = r.render(t, summary_flag)
        image.save(args.out/name)
        (args.out/(name.replace('.png', '_AUDIT.json'))).write_text(json.dumps(audit, ensure_ascii=False, indent=2)+'\n')
    with (args.out/'TIMELINE_AUDIT.jsonl').open('w') as stream:
        for row in audits:
            stream.write(json.dumps(row, ensure_ascii=False)+'\n')
    source_names = ['navigation_paths.jsonl', 'navigation_feedback.jsonl', 'obstacle_events.jsonl',
                    'NAVIGATION_RESULT.json', 'GATE_RESULT.json', 'CASE.json', 'map/map.yaml', 'map/map.pgm']
    sources = [dict(path=n, bytes=(args.case/n).stat().st_size, sha256=sha(args.case/n)) for n in source_names]
    (args.out/'SOURCE_MANIFEST.json').write_text(json.dumps(dict(case=args.case.name, files=sources), indent=2)+'\n')
    assert all(row['displayed_plan_stamp'] <= row['animation_stamp']+1e-8 for row in audits)
    assert all(row['displayed_feedback_stamp'] <= row['animation_stamp']+1e-8 for row in audits)
    assert all(row['obstacle_visible'] == (row['animation_stamp'] >= r.trigger) for row in audits)
    assert not any(row['alternate_route_visible'] for row in audits if row['animation_stamp'] < r.alt['stamp'])
    cap = cv2.VideoCapture(str(video))
    decoded = 0
    while True:
        okay, frame = cap.read()
        if not okay:
            break
        assert frame.shape == (900, 1600, 3)
        decoded += 1
    cap.release()
    assert decoded == len(audits)
    verification = dict(case=args.case.name, fps=args.fps, speed=args.speed, decoded_frames=decoded,
                        duration_s=decoded/args.fps, simulated_start=r.start, simulated_end=r.end,
                        end_summary_seconds=3, obstacle_trigger_s=r.trigger,
                        first_alternate_route_stamp_s=r.alt['stamp'],
                        published_alternate_delay_from_event_s=r.alt['stamp']-r.trigger,
                        delay_scope='First recorded global /plan entering x < -11 after asset insertion, not end-to-end hazard response latency.',
                        estimated_trace_length_m=float(r.distance[-1]), native_status=r.nav['native_status'],
                        estimated_goal_error_m=r.nav['estimated_goal_error_m'], gate_fault=r.gate['fault'],
                        future_plan_leak_checks_passed=True, future_feedback_leak_checks_passed=True,
                        truth_trajectory_loaded=False, native_video=False,
                        ppo_b_passed=False, final_result_timestamp_available=False)
    (args.out/'VERIFICATION.json').write_text(json.dumps(verification, ensure_ascii=False, indent=2)+'\n')
    manifest = [dict(path=str(p.relative_to(HERE)), bytes=p.stat().st_size, sha256=sha(p))
                for p in sorted(HERE.rglob('*')) if p.is_file() and p.name != 'MANIFEST.json' and '__pycache__' not in p.parts]
    (HERE/'MANIFEST.json').write_text(json.dumps(dict(files=manifest), ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(verification, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
