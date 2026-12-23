#!/usr/bin/env python3
"""Compose one real semantic navigation execution and its observer recording.

No fallback to another case is performed.  A successful clip requires matching
NAVIGATING/SUCCEEDED events and a successful native action in the selected case.
Observer JPEGs are selected by completion availability, not requested time.
"""
import argparse
from bisect import bisect_right
import csv
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps
import yaml

HERE = Path(__file__).resolve().parent
RESAMPLE = getattr(Image, 'Resampling', Image)
BG, PANEL, WHITE, MUTED = '#101c2c', '#19283b', '#eef4fc', '#a7b8cc'
TEAL, ORANGE, PURPLE, RED = '#40d4ce', '#ffad41', '#ba9bff', '#ff5576'
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLD = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()


class NavigationRenderer:
    def __init__(self, case, survey_map, task_id, preview_id, boundary):
        self.case, self.survey_map = case, survey_map
        self.task_id, self.preview_id = task_id, preview_id
        self.result_file = case/'semantic_tasks'/f'{task_id}.json'
        self.preview_file = case/'semantic_tasks'/f'{preview_id}.json'
        self.result = json.loads(self.result_file.read_text())
        self.preview = json.loads(self.preview_file.read_text())
        if self.result.get('request', {}).get('task_id') != task_id:
            raise ValueError('Selected result does not match requested task_id.')
        if not (self.result.get('passed') is True and self.result.get('native_status') == 4
                and self.result.get('state') == 'SUCCEEDED'):
            raise ValueError('Selected case did not pass natively; no successful video is generated or substituted.')
        self.events = [r for r in read_jsonl(case/'semantic_tasks.jsonl') if r.get('task_id') == task_id]
        navigating = [r for r in self.events if r['state'] == 'NAVIGATING']
        succeeded = [r for r in self.events if r['state'] == 'SUCCEEDED']
        selected = [r for r in self.events if r['state'] == 'SELECTED']
        if not (len(navigating) == len(succeeded) == len(selected) == 1):
            raise ValueError('Expected exactly one real SELECTED, NAVIGATING and SUCCEEDED event for this execution.')
        self.nav_stamp, self.success_stamp = navigating[0]['stamp'], succeeded[0]['stamp']
        self.selected_stamp = selected[0]['stamp']
        if not self.selected_stamp <= self.nav_stamp < self.success_stamp:
            raise ValueError('Task event ordering is inconsistent.')
        if abs(self.result['finished_stamp'] - self.success_stamp) > .05:
            raise ValueError('Saved result and actual success event disagree in simulation time.')
        self.selected = self.result['selected_object']
        self.goal = self.result['goal']
        self.planned = np.asarray(self.result['planned_path'], dtype=float)
        if self.planned.ndim != 2 or self.planned.shape[1] < 2 or len(self.planned) < 2:
            raise ValueError('No actual planned_path in this execution.')
        if self.preview.get('selected_object', {}).get('object_id') != self.selected['object_id']:
            raise ValueError('Preview and execution selected different semantic regions.')
        if selected[0]['object']['object_id'] != self.selected['object_id']:
            raise ValueError('Saved selection disagrees with live task event.')
        if np.linalg.norm(np.subtract(selected[0]['goal'], self.goal)) > 1e-5:
            raise ValueError('Saved goal disagrees with live selection event.')
        if self.result.get('request', {}).get('preview_task_id') != preview_id:
            raise ValueError('Execution is not bound to the requested preview task.')

        self.region_file = survey_map/'NAVIGATION_REGIONS.json'
        self.regions_doc = json.loads(self.region_file.read_text())
        self.regions = self.regions_doc['objects']
        if self.selected['object_id'] not in {r['object_id'] for r in self.regions}:
            raise ValueError('Selected semantic region is absent from supplied saved map.')
        binding = self.regions_doc.get('world_to_map', {})
        actual_sha = sha(case/'map/map.pgm')
        if binding.get('planning_map_sha256') != actual_sha:
            raise ValueError('Saved semantic layer does not match this CASE planning map SHA.')
        if self.regions_doc.get('frame_id') != 'map':
            raise ValueError('Only a bound map-frame semantic layer is supported.')

        self.frames_file = case/'observer_video/frames.csv'
        self.video_rows = []
        for index, row in enumerate(csv.DictReader(self.frames_file.open())):
            requested, completed = float(row['requested_sim_s']), float(row['completed_sim_s'])
            if not (math.isfinite(requested) and math.isfinite(completed) and requested <= completed):
                raise ValueError('Invalid observer request/completion timestamps.')
            frame = case/'observer_video'/row['file']
            if not frame.is_file() or frame.parent != case/'observer_video':
                raise ValueError('Observer index references a missing or non-local JPEG.')
            self.video_rows.append(dict(requested=requested, completed=completed,
                                        file=frame, frame=row['frame'], csv_row=index))
        self.video_rows.sort(key=lambda r: (r['completed'], r['requested'], r['csv_row']))
        if not self.video_rows:
            raise ValueError('No original observer recording found in this CASE.')
        self.video_times = [r['completed'] for r in self.video_rows]
        # Asynchronous completions can arrive out of request order.  Keep the
        # newest requested image among completed images, without looking ahead.
        self.available_video = []
        best = None
        for row in self.video_rows:
            if best is None or (row['requested'],row['completed']) > (best['requested'],best['completed']):
                best = row
            self.available_video.append(best)
        # Shutdown may finish between observer samples. Permit at most one
        # 2.5 Hz sample interval, explicitly labelled as a held image; the
        # success event itself must still come from this real execution.
        self.tail_hold = max(0., self.success_stamp-self.video_times[-1])
        if self.video_times[0] > self.nav_stamp or self.tail_hold > .4+1e-6:
            raise ValueError('Original recording does not cover execution within one observer interval.')
        self.start = max(self.video_times[0], self.nav_stamp-boundary)
        self.end = max(self.success_stamp, min(self.video_times[-1], self.success_stamp+boundary))
        self.trace = []
        for row in read_jsonl(case/'localization_probe.jsonl'):
            pose = row.get('transforms', {}).get('map->chassis')
            if pose:
                self.trace.append(dict(available=max(row['stamp'], pose['stamp']),
                                       stamp=pose['stamp'], log_stamp=row['stamp'],
                                       xyz=pose['xyz'], quat=pose['xyzw']))
        self.trace.sort(key=lambda r:r['available'])
        self.trace_times = [r['available'] for r in self.trace]
        if not self.trace or self.trace_times[0] > self.nav_stamp:
            raise ValueError('No estimated map->chassis trace before navigation starts.')
        self.fonts, self.images = {}, {}
        self.base = self.make_base()

    def font(self, size, bold=False):
        key = (size, bold)
        if key not in self.fonts:
            self.fonts[key] = ImageFont.truetype(BOLD if bold else FONT, size)
        return self.fonts[key]

    def text(self, d, xy, text, size=20, fill=WHITE, bold=False):
        d.text(xy, text, font=self.font(size,bold), fill=fill)

    def wrapped(self, d, xy, text, width, size=22, fill=WHITE):
        line, y = '', xy[1]
        for char in text:
            candidate = line + char
            if line and d.textbbox((0,0),candidate,font=self.font(size))[2] > width:
                self.text(d,(xy[0],y),line,size,fill)
                line, y = char, y+size+8
            else:
                line = candidate
        self.text(d,(xy[0],y),line,size,fill)

    def world(self, point):
        xmin,xmax,ymin,ymax = self.bounds
        l,t,r,b = self.maprect
        return round(l+(point[0]-xmin)/(xmax-xmin)*(r-l)), round(b-(point[1]-ymin)/(ymax-ymin)*(b-t))

    def make_base(self):
        image = Image.new('RGB',(1600,900),BG)
        d = ImageDraw.Draw(image)
        self.text(d,(42,22),'加载已存语义地图 → 语言选择箱堆 → 自主导航',34,bold=True)
        self.text(d,(44,78),f'{self.case.name}  |  同一次真实执行  |  4× 仿真时间',18,MUTED)
        d.rounded_rectangle((32,124,842,790),16,fill=PANEL)
        d.rounded_rectangle((864,124,1568,790),16,fill=PANEL)
        self.text(d,(54,140),'保存语义层 + 本次实际规划与估计轨迹',23,bold=True)
        self.text(d,(886,140),'第三人称跟随：原始观察者录像',23,bold=True)
        self.bounds = (-22.,7.,2.,29.)
        height = 502
        width = round(height*29/27)
        self.maprect = (80,202,80+width,202+height)
        meta = yaml.safe_load((self.case/'map/map.yaml').read_text())
        prior = Image.open(self.case/'map/map.pgm').convert('RGB')
        xmin,xmax,ymin,ymax = self.bounds
        ox,oy,_ = meta['origin'];res=meta['resolution']
        crop = (round((xmin-ox)/res), round(prior.height-(ymax-oy)/res),
                round((xmax-ox)/res), round(prior.height-(ymin-oy)/res))
        image.paste(prior.crop(crop).resize((width,height),RESAMPLE.NEAREST),(80,202))
        for x in range(-20,8,5):
            px,py = self.world((x,ymin))
            self.text(d,(px-13,py+7),str(x),15,MUTED)
        for y in range(5,30,5):
            px,py = self.world((xmin,y))
            self.text(d,(px-32,py-10),str(y),15,MUTED)
        self.text(d,(48,174),'Y (m)',15,MUTED)
        self.text(d,(631,705),'X (m)',15,MUTED)
        for region in self.regions:
            x,y = self.world(region['position_xy'])
            d.ellipse((x-3,y-3,x+3,y+3),fill=ORANGE)
        self.text(d,(658,216),'已加载区域',17,MUTED)
        self.text(d,(657,242),str(len(self.regions)),39,ORANGE,True)
        self.text(d,(658,315),'初始规划',17,MUTED)
        self.text(d,(886,185),'语言请求',17,MUTED)
        self.wrapped(d,(990,182),'“'+self.result['request']['text']+'”',545,21)
        self.text(d,(44,820),'先验几何底图 + 已保存 RGB-D 语义区域；目标是安全观察点，并非箱堆表面。',20,MUTED)
        self.text(d,(44,853),'轨迹使用估计 TF；右图按观察者录像完成可用时间取帧，不代表精确传感器时间。',19,MUTED)
        d.line((63,755,98,755),fill=PURPLE,width=3)
        self.text(d,(108,739),'本次初始规划',17)
        d.line((283,755,318,755),fill=TEAL,width=4)
        self.text(d,(328,739),'估计轨迹',17)
        d.ellipse((475,749,487,761),fill=ORANGE)
        self.text(d,(498,739),'箱堆区域',17)
        d.ellipse((645,749,657,761),fill=RED)
        self.text(d,(666,739),'观察目标',17)
        return image

    def render(self, stamp):
        image = self.base.copy();d = ImageDraw.Draw(image)
        selected_visible = stamp >= self.selected_stamp
        self.text(d,(657,344),f"{self.result['path_length_m']:.1f}m" if selected_visible else '—',28,WHITE,True)
        if selected_visible:
            planned = [self.world(p) for p in self.planned]
            d.line(planned,fill=PURPLE,width=3)
            tx,ty = self.world(self.selected['position_xy'])
            d.ellipse((tx-11,ty-11,tx+11,ty+11),outline='#f5bf4f',width=3)
            gx,gy = self.world(self.goal)
            # This beacon is a post-production map annotation, never scene data.
            for off in (0,1):
                d.line((gx-7-off,gy-7-off,gx+7+off,gy+7+off),fill=RED,width=3)
                d.line((gx-7-off,gy+7+off,gx+7+off,gy-7-off),fill=RED,width=3)
        count = bisect_right(self.trace_times,stamp+1e-9)
        visible_trace = [r for r in self.trace[:count] if r['available'] >= self.start]
        # Include one real pre-boundary pose as a starting point, if present.
        prior_count = bisect_right(self.trace_times,self.start)
        if prior_count and visible_trace and self.trace[prior_count-1] != visible_trace[0]:
            visible_trace.insert(0,self.trace[prior_count-1])
        if len(visible_trace)>1:
            d.line([self.world(r['xyz'])for r in visible_trace],fill=TEAL,width=4)
        latest = self.trace[count-1] if count else None
        if latest:
            q=latest['quat'];yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
            x,y = self.world(latest['xyz'])
            d.polygon([(x+11*math.cos(yaw),y-11*math.sin(yaw)),
                       (x+7*math.cos(yaw+2.5),y-7*math.sin(yaw+2.5)),
                       (x+7*math.cos(yaw-2.5),y-7*math.sin(yaw-2.5))],fill='#144f6e',outline=WHITE)
        index = bisect_right(self.video_times,stamp+1e-9)-1
        if index < 0:
            raise ValueError('No completed observer frame available at animation time.')
        row = self.available_video[index]
        key = row['file']
        if key not in self.images:
            self.images[key] = Image.open(key).convert('RGB')
        raw = ImageOps.contain(self.images[key],(640,432),RESAMPLE.BILINEAR)
        px,py = 896+(640-raw.width)//2,252+(432-raw.height)//2
        image.paste(raw,(px,py));d=ImageDraw.Draw(image)
        if stamp < self.nav_stamp:
            state,color = '规划确认',MUTED
        elif stamp < self.success_stamp:
            state,color = '执行中',TEAL
        else:
            state,color = '到达成功', '#77e69b'
        self.text(d,(658,409),'原生任务状态',17,MUTED)
        self.text(d,(657,439),state,24,color,True)
        self.text(d,(658,513),'仿真时刻',17,MUTED)
        self.text(d,(657,543),f'{stamp:.1f}s',28,WHITE,True)
        if stamp>=self.success_stamp:
            self.text(d,(658,618),'估计到点误差',16,MUTED)
            self.text(d,(657,647),f"{100*self.result['final_estimated_goal_error_m']:.1f}cm",25,WHITE,True)
        elif latest:
            remain=float(np.linalg.norm(np.subtract(latest['xyz'][:2],self.goal[:2])))
            self.text(d,(658,618),'距观察目标',16,MUTED)
            self.text(d,(657,647),f'{remain:.1f}m',25,WHITE,True)
        self.text(d,(896,702),f"观察采样：请求 {row['requested']:.3f}s  /  完成可用 {row['completed']:.3f}s",17,MUTED)
        caption = ('录像已结束，保持末帧；到达状态来自任务日志' if stamp>self.video_times[-1]
                   else '独立观察相机，非算法相机')
        self.text(d,(896,737),f"画面已可用 {stamp-row['completed']:.3f}s  |  {caption}",17,MUTED)
        progress=(stamp-self.start)/(self.end-self.start)
        d.rounded_rectangle((44,800,1556,805),2,fill='#28394f')
        d.rounded_rectangle((44,800,max(48,round(44+1512*progress)),805),2,fill=TEAL)
        audit=dict(animation_stamp=stamp,observer_file=str(row['file'].relative_to(self.case)),
                   observer_requested_sim_s=row['requested'],observer_completed_sim_s=row['completed'],
                   observer_available_age_sim_s=stamp-row['completed'],
                   trace_latest_available=latest['available'] if latest else None,
                   displayed_state=state,selected_goal_displayed=selected_visible,
                   selected_event_stamp=self.selected_stamp,success_event_stamp=self.success_stamp,
                   estimator_source='recorded estimated map->chassis TF probe',truth_used=False)
        assert row['completed']<=stamp+1e-8
        assert latest is None or latest['available']<=stamp+1e-8
        return image,audit


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',required=True,type=Path)
    parser.add_argument('--survey-map',required=True,type=Path)
    parser.add_argument('--task-id',default='execute_far_heap')
    parser.add_argument('--preview-id',default='preview_far_heap')
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--fps',type=int,default=12)
    parser.add_argument('--speed',type=float,default=4.)
    parser.add_argument('--boundary',type=float,default=.5,help='Maximum simulation seconds either side of the execution.')
    args=parser.parse_args()
    if args.speed<=0 or args.fps<=0 or not 0<=args.boundary<=.5:
        parser.error('Positive speed/fps and boundary within [0,.5] are required.')
    try:
        renderer=NavigationRenderer(args.case.resolve(),args.survey_map.resolve(),args.task_id,args.preview_id,args.boundary)
    except (KeyError,ValueError,FileNotFoundError) as error:
        print(json.dumps(dict(case=str(args.case),task_id=args.task_id,rendered=False,error=str(error),
                              substituted_case=False),ensure_ascii=False,indent=2))
        raise SystemExit(2)
    args.output.mkdir(parents=True,exist_ok=False)
    times=list(np.arange(renderer.start,renderer.end,args.speed/args.fps))+[renderer.end]
    video=args.output/'SEMANTIC_NAVIGATION_4X.mp4'
    codec='avc1';writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*codec),args.fps,(1600,900))
    if not writer.isOpened():
        codec='mp4v';writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*codec),args.fps,(1600,900))
    if not writer.isOpened():
        raise RuntimeError('No existing OpenCV video encoder opened; no software was installed.')
    audit=[]
    for index,stamp in enumerate(times):
        image,row=renderer.render(float(stamp))
        writer.write(cv2.cvtColor(np.asarray(image),cv2.COLOR_RGB2BGR));row['video_frame']=index;audit.append(row)
        if index%96==0:print(json.dumps(dict(frame=index,total=len(times),stamp=stamp)),flush=True)
    writer.release()
    stages=[]
    for index,fraction in enumerate((0.,.35,.7,1.),1):
        stamp=renderer.start+fraction*(renderer.end-renderer.start)
        image,row=renderer.render(stamp);name=f'NAV_STAGE_{index:02d}.png';image.save(args.output/name)
        stages.append(dict(file=name,stamp=stamp,state=row['displayed_state']))
    (args.output/'NAVIGATION_TIMELINE_AUDIT.jsonl').write_text(''.join(json.dumps(r,ensure_ascii=False)+'\n'for r in audit))
    source_files=[renderer.case/'CASE.json',renderer.case/'semantic_tasks.jsonl',renderer.result_file,
                  renderer.preview_file,renderer.frames_file,renderer.case/'localization_probe.jsonl',
                  renderer.case/'map/map.yaml',renderer.case/'map/map.pgm',renderer.region_file]
    used_frames=sorted({r['observer_file']for r in audit})
    source_files += [renderer.case/f for f in used_frames]
    (args.output/'SOURCE_MANIFEST.json').write_text(json.dumps(dict(case=str(renderer.case),survey_map=str(renderer.survey_map),
        files=[dict(path=str(p.relative_to(renderer.case))if p.is_relative_to(renderer.case)else 'survey_map/'+p.name,
                    bytes=p.stat().st_size,sha256=sha(p))for p in source_files]),indent=2)+'\n')
    cap=cv2.VideoCapture(str(video));decoded=0
    while True:
        ok,frame=cap.read()
        if not ok:break
        assert frame.shape==(900,1600,3);decoded+=1
    cap.release();assert decoded==len(times)
    report=dict(case=renderer.case.name,task_id=args.task_id,preview_task_id=args.preview_id,
                source_date='from the supplied CASE; no historical substitution',single_execution_only=True,
                live_screen_capture_source=True,postproduction_map_overlay=True,
                observer_timebase='completed_sim_s availability; requested/completed bracket is not an exact sensor timestamp',
                native_status=renderer.result['native_status'],native_passed=renderer.result['passed'],
                navigating_stamp=renderer.nav_stamp,succeeded_stamp=renderer.success_stamp,
                clip_start=renderer.start,clip_end=renderer.end,boundary_limit_sim_s=args.boundary,
                final_frame_hold_sim_s=renderer.tail_hold,maximum_allowed_tail_hold_sim_s=.4,
                initial_planned_path_m=renderer.result['path_length_m'],stored_region_count=len(renderer.regions),
                selected_object=renderer.selected,goal=renderer.goal,
                final_estimated_goal_error_m=renderer.result['final_estimated_goal_error_m'],
                observer_unique_frames=len(used_frames),output_frames=decoded,fps=args.fps,speed=args.speed,
                video_seconds=decoded/args.fps,width=1600,height=900,codec=codec,
                no_truth=True,no_actuator_publisher=True,no_future_observer_frames=True,
                stages=stages)
    (args.output/'VERIFICATION.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    files=sorted(p for p in args.output.iterdir()if p.is_file())
    (args.output/'MANIFEST.json').write_text(json.dumps(dict(files=[dict(path=p.name,bytes=p.stat().st_size,sha256=sha(p))for p in files]),indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
