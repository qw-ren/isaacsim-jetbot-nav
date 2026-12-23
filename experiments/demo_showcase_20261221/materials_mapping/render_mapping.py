#!/usr/bin/env python3
"""Render recorded RGB-D semantic mapping evidence without future geometry.

This is a historical-data reconstruction, not a live screen recording.  Only
confirmed saved anchors are drawn; final fused surface clouds are never loaded.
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

RESAMPLE = getattr(Image, 'Resampling', Image)

HERE = Path(__file__).resolve().parent
DEFAULT_DATA = Path('/home/liswnux/isaac-go2-ros2/data/cloud_warehouse/vision_map_20261216/persistent_region_trial/extracted')
FONT_PATH = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLD_PATH = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
BG = '#101c2c'
PANEL = '#19283b'
WHITE = '#eef4fc'
MUTED = '#a7b8cc'
ORANGE = '#ffad41'
TEAL = '#40d4ce'
CLASS_COLOR = {'box': '#ffad41', 'shelf': '#72d6ff', 'wall': '#b9bdce',
               'pallet': '#a7a0ff', 'barrier': '#ff6580', 'cart': '#4fdfac',
               'person': '#ff72c5', 'forklift': '#e4d26f', 'sign': '#7be9e2'}


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line]


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


class Renderer:
    def __init__(self, data):
        self.data = data
        self.survey = data / 'persistent02'
        self.case = data / 'cases/survey02'
        self.frames = read_jsonl(self.survey / 'frames/frames.jsonl')
        self.map = json.loads((self.survey / 'survey_map/MAP.json').read_text())
        self.source_files = [self.survey / 'frames/frames.jsonl',
                             self.survey / 'survey_map/MAP.json',
                             self.survey / 'survey_map/ASSOCIATIONS.jsonl',
                             self.survey / 'survey_map/NAVIGATION_REGIONS.json',
                             self.case / 'localization_probe.jsonl',
                             self.case / 'map/map.yaml', self.case / 'map/map.pgm']
        self.frame_available = []
        for row in self.frames:
            packet = row['packet']
            diag = packet['diagnostics']
            stamps = [packet['stamp'], row['rgb_stamp'], row['depth_stamp'],
                      diag['pose_stamp']] + [d['stamp'] for d in diag['detections']]
            self.frame_available.append(max(stamps))
        assert self.frame_available == sorted(self.frame_available)
        self.start, self.end = self.frame_available[0], self.frame_available[-1]
        stamp_to_available = {r['packet']['stamp']: t for r, t in zip(self.frames, self.frame_available)}
        associations = read_jsonl(self.survey / 'survey_map/ASSOCIATIONS.jsonl')
        observed_keys = {(a['object_id'], a['stamp'], tuple(a['bbox'])) for a in associations if a.get('object_id')}
        self.regions = []
        for obj in self.map['objects']:
            views = sorted(obj['views'], key=lambda v: v['stamp'])
            if len(views) < 3:
                continue
            # A saved anchor was frozen at the third observation by the actual
            # mapper.  Verify its saved observer before using that anchor.
            assert obj['navigation_observer'] == views[2]['camera_xyz']
            assert all((obj['object_id'], v['stamp'], tuple(v['bbox'])) in observed_keys for v in views)
            self.regions.append(dict(id=obj['object_id'], xy=obj['navigation_anchor'][:2],
                                     confirm=max(views[2]['stamp'], stamp_to_available[views[2]['stamp']]),
                                     views=[v['stamp'] for v in views]))
        self.trace = []
        for row in read_jsonl(self.case / 'localization_probe.jsonl'):
            pose = row.get('transforms', {}).get('map->chassis')
            if pose:
                self.trace.append(dict(available=max(row['stamp'], pose['stamp']),
                                       stamp=pose['stamp'], log_stamp=row['stamp'],
                                       xyz=pose['xyz'], quat=pose['xyzw']))
        self.trace.sort(key=lambda r: r['available'])
        self.trace_available = [r['available'] for r in self.trace]
        self.fonts = {}
        self.raw_images = {}
        self.base = self.make_base()

    def font(self, size, bold=False):
        key = (size, bold)
        if key not in self.fonts:
            self.fonts[key] = ImageFont.truetype(BOLD_PATH if bold else FONT_PATH, size)
        return self.fonts[key]

    def text(self, draw, xy, content, size=20, fill=WHITE, bold=False):
        draw.text(xy, content, font=self.font(size, bold), fill=fill)

    def world(self, xy):
        # Fixed view; no cinematic camera change or path interpolation.
        xmin, xmax, ymin, ymax = self.bounds
        left, top, right, bottom = self.maprect
        return (round(left + (xy[0] - xmin) / (xmax - xmin) * (right - left)),
                round(bottom - (xy[1] - ymin) / (ymax - ymin) * (bottom - top)))

    def make_base(self):
        image = Image.new('RGB', (1600, 900), BG)
        d = ImageDraw.Draw(image)
        self.text(d, (42, 22), '巡场观察 → 确认箱堆区域 → 持久语义地图', 34, bold=True)
        self.text(d, (44, 78), '12月16日原始实验重绘  |  RGB-D 检测 + 采集时刻估计 TF  |  4× 仿真时间', 20, MUTED)
        d.rounded_rectangle((32, 124, 842, 790), 16, fill=PANEL)
        d.rounded_rectangle((864, 124, 1568, 790), 16, fill=PANEL)
        self.text(d, (54, 140), '先验几何栅格 + 在线累积语义层', 24, bold=True)
        self.text(d, (886, 140), '原始 RGB + 当时检测结果', 24, bold=True)
        self.bounds = (-22.0, 7.0, 2.0, 29.0)
        # Equal metres per pixel.  Map occupies a centred square-height card.
        h = 502
        w = round(h * 29 / 27)
        left, top = 80, 202
        self.maprect = (left, top, left + w, top + h)
        meta = yaml.safe_load((self.case / 'map/map.yaml').read_text())
        prior = Image.open(self.case / 'map/map.pgm').convert('RGB')
        xmin, xmax, ymin, ymax = self.bounds
        ox, oy, _ = meta['origin']
        res = meta['resolution']
        crop = (round((xmin - ox) / res), round(prior.height - (ymax - oy) / res),
                round((xmax - ox) / res), round(prior.height - (ymin - oy) / res))
        prior = prior.crop(crop).resize((w, h), RESAMPLE.NEAREST)
        image.paste(prior, (left, top))
        for x in range(-20, 8, 5):
            px, py = self.world((x, ymin))
            d.line((px, py, px, py + 5), fill=MUTED, width=1)
            self.text(d, (px - 13, py + 7), str(x), 15, MUTED)
        for y in range(5, 30, 5):
            px, py = self.world((xmin, y))
            d.line((px - 5, py, px, py), fill=MUTED, width=1)
            self.text(d, (px - 32, py - 10), str(y), 15, MUTED)
        self.text(d, (left + w + 12, top + h - 4), 'X (m)', 15, MUTED)
        self.text(d, (left - 32, top - 28), 'Y (m)', 15, MUTED)
        d.line((63, 754, 100, 754), fill=TEAL, width=5)
        self.text(d, (110, 739), '估计运动轨迹', 18)
        d.ellipse((278, 747, 290, 759), fill=ORANGE)
        self.text(d, (300, 739), '箱堆表面锚点（≥3 次真实观测）', 18)
        self.text(d, (44, 819), '底图来自既有先验，并非本次 SLAM 新建；橙色点代表可查询区域，不代表独立箱子数量。', 20, MUTED)
        self.text(d, (44, 853), '历史数据按时间重绘，非实时屏幕录像；未使用真值轨迹、USD 物体标签或未来融合点云。', 19, MUTED)
        return image

    def render(self, t):
        image = self.base.copy()
        d = ImageDraw.Draw(image)
        i = max(0, bisect_right(self.frame_available, t + 1e-9) - 1)
        row = self.frames[i]
        assert self.frame_available[i] <= t + 1e-8
        count = bisect_right(self.trace_available, t + 1e-9)
        trace = self.trace[:count]
        points = [self.world(p['xyz']) for p in trace]
        if len(points) > 1:
            d.line(points, fill=TEAL, width=4)
            start = points[0]
            d.ellipse((start[0]-6, start[1]-6, start[0]+6, start[1]+6), fill='#78e69b', outline=WHITE, width=1)
        confirmed = [r for r in self.regions if r['confirm'] <= t + 1e-9]
        for region in confirmed:
            p = self.world(region['xy'])
            is_new = t - region['confirm'] < 4
            if is_new:
                d.ellipse((p[0]-10, p[1]-10, p[0]+10, p[1]+10), outline=ORANGE, width=2)
            d.ellipse((p[0]-4, p[1]-4, p[0]+4, p[1]+4), fill=ORANGE, outline='#674220', width=1)
        if trace:
            q = trace[-1]['quat']
            yaw = math.atan2(2*(q[3]*q[2] + q[0]*q[1]), 1-2*(q[1]**2+q[2]**2))
            x, y = points[-1]
            tri = [(x+11*math.cos(yaw), y-11*math.sin(yaw)),
                   (x+7*math.cos(yaw+2.5), y-7*math.sin(yaw+2.5)),
                   (x+7*math.cos(yaw-2.5), y-7*math.sin(yaw-2.5))]
            d.polygon(tri, fill='#144f6e', outline='#ffffff')
        rgb_path = self.survey / 'frames' / (row['file'] + '.png')
        if i not in self.raw_images:
            self.raw_images[i] = Image.open(rgb_path).convert('RGB')
        raw = self.raw_images[i].resize((640, 480), RESAMPLE.BILINEAR)
        image.paste(raw, (896, 202))
        d = ImageDraw.Draw(image)
        detections = row['packet']['diagnostics']['detections']
        # Native detector labels are kept, including its errors and image edges.
        for det in sorted(detections, key=lambda v: v['class_name'] == 'box'):
            x1,y1,x2,y2 = det['bbox']
            box = tuple(round(v) for v in (896+2*x1,202+2*y1,896+2*x2,202+2*y2))
            color = CLASS_COLOR.get(det['class_name'], '#ffffff')
            d.rectangle(box, outline=color, width=3 if det['class_name']=='box' else 1)
            label = f"{det['class_name']} {det['confidence']:.2f}"
            font = self.font(14)
            width = d.textbbox((0,0), label, font=font)[2]
            lx = min(box[0], 1536-width-8)
            ly = max(202, box[1]-22)
            d.rectangle((lx,ly,lx+width+7,ly+22), fill='#102231')
            d.text((lx+3,ly-1), label, font=font, fill=color)
        self.text(d, (896, 698), f"RGB / depth stamp: {row['rgb_stamp']:.3f} / {row['depth_stamp']:.3f} s", 18, MUTED)
        self.text(d, (896, 732), f"{len(detections)} 个当时检测框  |  原始分辨率 320 × 240", 18, MUTED)
        # Stats are derived only from evidence already available at t.
        self.text(d, (658, 237), '已确认区域', 18, MUTED)
        self.text(d, (657, 265), str(len(confirmed)), 52, ORANGE, bold=True)
        self.text(d, (658, 362), '已采集帧', 18, MUTED)
        self.text(d, (658, 391), str(i+1), 38, WHITE, bold=True)
        self.text(d, (658, 479), '仿真时刻', 18, MUTED)
        self.text(d, (657, 514), f'{t:.1f}s', 30, WHITE, bold=True)
        d.rounded_rectangle((658, 590, 794, 628), 8, fill='#264452')
        self.text(d, (675, 595), '区域累积', 19, TEAL, bold=True)
        progress = (t-self.start)/(self.end-self.start)
        d.rounded_rectangle((44, 800, 1556, 805), 2, fill='#28394f')
        d.rounded_rectangle((44, 800, max(48, round(44+1512*progress)), 805), 2, fill=TEAL)
        audit = dict(animation_stamp=t, rgb_file=str(rgb_path.relative_to(self.data)),
                     packet_stamp=row['packet']['stamp'], rgb_stamp=row['rgb_stamp'],
                     depth_stamp=row['depth_stamp'], source_available=self.frame_available[i],
                     trace_latest_available=trace[-1]['available'] if trace else None,
                     confirmed_region_ids=[r['id'] for r in confirmed],
                     source_frame_number=i+1)
        assert all(r['confirm'] <= t + 1e-8 for r in confirmed)
        return image, audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-root', type=Path, default=DEFAULT_DATA)
    parser.add_argument('--output', type=Path, default=HERE/'generated')
    parser.add_argument('--fps', type=int, default=12)
    parser.add_argument('--speed', type=float, default=4.)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    r = Renderer(args.data_root)
    times = list(np.arange(r.start, r.end, args.speed/args.fps)) + [r.end]
    video = args.output/'SEMANTIC_MAPPING_HISTORY_4X.mp4'
    codec = 'avc1'
    writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*codec), args.fps, (1600,900))
    if not writer.isOpened():
        codec = 'mp4v'
        writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*codec), args.fps, (1600,900))
    if not writer.isOpened():
        raise RuntimeError('Neither existing OpenCV avc1 nor mp4v encoder opened; no packages were installed.')
    audit = []
    for i, t in enumerate(times):
        image, row = r.render(float(t))
        writer.write(cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2BGR))
        row['video_frame'] = i
        audit.append(row)
        if i % 96 == 0:
            print(json.dumps(dict(frame=i,total=len(times),stamp=t,regions=len(row['confirmed_region_ids']))), flush=True)
    writer.release()
    stages = []
    for index, fraction in enumerate((.1,.4,.7,1.),1):
        t = r.start + fraction*(r.end-r.start)
        image, row = r.render(t)
        name = f'STAGE_{index:02d}.png'
        image.save(args.output/name)
        stages.append(dict(file=name, stamp=t, regions=len(row['confirmed_region_ids']),
                           source_frame_number=row['source_frame_number']))
    (args.output/'TIMELINE_AUDIT.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in audit))
    # Include source hashes for every raw RGB used, without duplicating originals.
    r.source_files += sorted(r.survey.joinpath('frames').glob('*.png'))
    inputs = [dict(path=str(p.relative_to(args.data_root)), bytes=p.stat().st_size, sha256=sha(p)) for p in r.source_files]
    (args.output/'SOURCE_MANIFEST.json').write_text(json.dumps(dict(data_root=str(args.data_root),files=inputs),indent=2)+'\n')
    cap = cv2.VideoCapture(str(video))
    decoded = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        assert frame.shape == (900,1600,3)
        decoded += 1
    cap.release()
    assert decoded == len(times), (decoded,len(times))
    result = dict(source_case='region_survey_20261216_02', source_date='2026-12-16',
                  historical_data_redraw=True, live_screen_recording=False,
                  prior_geometry_map=True, new_occupancy_slam=False,
                  uses_truth=False, uses_usd_object_labels=False, reads_final_point_clouds=False,
                  anchor_rule='saved anchor frozen at third observed view; saved observer equals third-view camera',
                  frames_available_only_at_or_before_animation=True,
                  codec=codec, width=1600,height=900,fps=args.fps,speed=args.speed,
                  simulation_start=r.start,simulation_end=r.end,video_frames=decoded,
                  video_seconds=decoded/args.fps,source_rgb_frames=len(r.frames),
                  final_confirmed_regions=len(r.regions),physical_box_count_claim=False,
                  stages=stages)
    (args.output/'VERIFICATION.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    output_files = sorted(p for p in args.output.iterdir() if p.is_file())
    (args.output/'MANIFEST.json').write_text(json.dumps(dict(files=[dict(path=p.name,bytes=p.stat().st_size,sha256=sha(p))for p in output_files]),indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__ == '__main__':
    main()
