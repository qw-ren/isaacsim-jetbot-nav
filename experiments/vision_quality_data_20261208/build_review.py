"""Build an offline human annotation workspace; no prediction becomes truth."""
import json
import argparse
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parent)
root = parser.parse_args().root.resolve()
records = [json.loads(line) for line in (root / 'manifest.jsonl').read_text(encoding='utf8').splitlines()]
classes = ['shelf','wall','box','pallet','barrier','cart','sign','person','forklift']
data = {'schema':'atongmu.human_annotations.v1','classes':classes,'images':[
    dict(r, boxes=[], status='unreviewed', reviewer='', reviewed_at=None) for r in records]}
(root / 'annotations_template.json').write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf8')
page = r'''<!doctype html><meta charset="utf-8"><title>仓储九类人工标注</title>
<style>body{font:16px system-ui;margin:24px;background:#f4f6f8;color:#17202a}button,select,input{font:inherit;margin:4px;padding:6px}canvas{background:#222;touch-action:none;cursor:crosshair;width:640px;height:480px}main{display:flex;gap:24px}aside{max-width:560px}li{margin:10px 0}small{display:block;line-height:1.6}.warn{color:#a33}#note{font-weight:bold}</style>
<h1>仓储九类人工标注</h1><p>在图像上拖拽绘制可见范围框。叉车整车只建一个框；无法辨识的区域勾选“忽略”。逐图核对全部目标后再确认。此文件初始没有人工真值。</p>
<button id="prev">上一张</button><input id="index" type="number" min="1" value="1" style="width:80px"><button id="next">下一张</button><span id="position"></span>
<main><div><canvas id="canvas" width="320" height="240"></canvas><div id="note"></div><small id="source"></small></div><aside>
<select id="category"></select><label><input id="ignore" type="checkbox">忽略区域</label><label><input id="occluded" type="checkbox">遮挡</label><label><input id="truncated" type="checkbox">截断</label>
<ol id="boxes"></ol><hr><label>复核人 <input id="reviewer" placeholder="真实姓名或标注者标识"></label><br><label><input id="complete" type="checkbox">已检查全部九类目标及忽略区域</label><br><button id="confirm">确认本帧人工复核</button><button id="export">导出全部标注 JSON</button><p>继续上次标注：<input id="import" type="file" accept=".json"></p>
<small class="warn">编辑框会撤销本帧复核。请导出文件保存；关闭页面前未导出的修改会丢失。存在忽略区域的图像不能直接导出为普通 YOLO 空标签，需要训练器支持忽略区或排除该图。</small></aside></main>
<script>let dataset=__DATA__, i=0, start=null, image=new Image();
const $=id=>document.getElementById(id),cv=$('canvas'),ctx=cv.getContext('2d');
dataset.classes.forEach((n,k)=>{let o=document.createElement('option');o.value=k;o.textContent=k+' '+n;$('category').append(o)});
function invalidate(){let r=dataset.images[i];r.status='unreviewed';r.reviewer='';r.reviewed_at=null;$('complete').checked=false}
function draw(){ctx.clearRect(0,0,320,240);ctx.drawImage(image,0,0,320,240);dataset.images[i].boxes.forEach((b,k)=>{ctx.strokeStyle=b.ignore?'#ffab00':'#00e676';ctx.lineWidth=1;ctx.strokeRect(b.bbox[0],b.bbox[1],b.bbox[2]-b.bbox[0],b.bbox[3]-b.bbox[1]);ctx.fillStyle=ctx.strokeStyle;ctx.font='9px sans-serif';ctx.fillText((k+1)+' '+(b.ignore?'IGNORE':dataset.classes[b.class_id]),b.bbox[0],Math.max(10,b.bbox[1]-2))})}
function list(){let r=dataset.images[i];$('boxes').replaceChildren();r.boxes.forEach((b,k)=>{let li=document.createElement('li');li.textContent=(b.ignore?'忽略':dataset.classes[b.class_id])+' '+b.bbox.join(', ')+' '+(b.occluded?'遮挡 ':'')+(b.truncated?'截断 ':'');let del=document.createElement('button');del.textContent='删除';del.onclick=()=>{r.boxes.splice(k,1);invalidate();list();draw()};li.append(del);$('boxes').append(li)});$('note').textContent=r.status==='human_reviewed'?'已人工复核：'+r.reviewer:'待人工复核';}
function show(){let r=dataset.images[i];$('index').value=i+1;$('position').textContent=(i+1)+' / '+dataset.images.length;$('source').textContent=r.image+' | '+r.source_group+' | '+r.split_role;$('complete').checked=false;image.onload=draw;image.src=r.image;list()}
function point(e){let r=cv.getBoundingClientRect();return [Math.max(0,Math.min(320,(e.clientX-r.left)*320/r.width)),Math.max(0,Math.min(240,(e.clientY-r.top)*240/r.height))]}
cv.onpointerdown=e=>{start=point(e);cv.setPointerCapture(e.pointerId)};
cv.onpointerup=e=>{if(!start)return;let p=point(e),b=[Math.min(start[0],p[0]),Math.min(start[1],p[1]),Math.max(start[0],p[0]),Math.max(start[1],p[1])].map(x=>Math.round(x*10)/10);start=null;if(b[2]-b[0]<1||b[3]-b[1]<1)return;dataset.images[i].boxes.push({class_id:+$('category').value,bbox:b,ignore:$('ignore').checked,occluded:$('occluded').checked,truncated:$('truncated').checked,provenance:'human_drawn'});invalidate();list();draw()};
$('prev').onclick=()=>{i=Math.max(0,i-1);show()};$('next').onclick=()=>{i=Math.min(dataset.images.length-1,i+1);show()};$('index').onchange=()=>{i=Math.max(0,Math.min(dataset.images.length-1,(+$('index').value||1)-1));show()};
$('confirm').onclick=()=>{let name=$('reviewer').value.trim();if(!name||!$('complete').checked){alert('请填写复核人并确认检查全部目标');return}let r=dataset.images[i];r.status='human_reviewed';r.reviewer=name;r.reviewed_at=new Date().toISOString();list()};
$('export').onclick=()=>{let blob=new Blob([JSON.stringify(dataset,null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='warehouse_annotations_reviewed.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000)};
$('import').onchange=async e=>{try{let d=JSON.parse(await e.target.files[0].text());if(d.schema!==dataset.schema||JSON.stringify(d.classes)!==JSON.stringify(dataset.classes)||d.images.length!==dataset.images.length||d.images.some((r,k)=>r.sha256!==dataset.images[k].sha256||r.image!==dataset.images[k].image))throw Error('类别、图片或哈希不匹配');if(d.images.some(r=>!Array.isArray(r.boxes)||r.boxes.some(b=>!Number.isInteger(b.class_id)||b.class_id<0||b.class_id>8||!Array.isArray(b.bbox)||b.bbox.length!==4||b.bbox.some(x=>!Number.isFinite(x))||b.bbox[0]<0||b.bbox[1]<0||b.bbox[2]>320||b.bbox[3]>240||b.bbox[2]<=b.bbox[0]||b.bbox[3]<=b.bbox[1])))throw Error('无效标签');dataset=d;show()}catch(err){alert('导入失败：'+err.message)}};show();</script>'''
(root / 'annotation_review.html').write_text(page.replace('__DATA__', json.dumps(data, ensure_ascii=False)), encoding='utf8')
print('Prepared',len(records),'unreviewed frames; human-reviewed=0')
