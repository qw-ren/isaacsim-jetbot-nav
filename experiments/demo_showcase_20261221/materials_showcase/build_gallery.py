"""Offline index for the artifact package, with no remote assets or network calls."""
from pathlib import Path
import html,json
from html.parser import HTMLParser
R=Path(__file__).resolve().parent;B=R.parent
videos=[
 ('首选 · 约两分钟章节总片','materials_showcase/reel_native/WAREHOUSE_DEMO_REEL.mp4','materials_showcase/reel_native/CHAPTER_04.png','实录＋历史回绘按章节和日期标明；无声，可现场讲解。'),
 ('巡场构建语义地图','materials_mapping/generated/SEMANTIC_MAPPING_HISTORY_4X.mp4','materials_mapping/generated/STAGE_02.png','39.33秒 · 历史RGB-D与估计TF按时间回绘'),
 ('保存地图 → 语言选择 → 导航到达','materials_mapping/native02/SEMANTIC_NAVIGATION_4X.mp4','materials_mapping/native02/NAV_STAGE_04.png','17.75秒 · 12月23日同次原生实录 · 估计误差3.38cm'),
 ('动态封路 → 撤回 → 换通道','materials_showcase/native_b/DWB_B_NATIVE_REPLAN_4X.mp4','materials_showcase/native_b/B_STAGE_02.png','22.50秒 · 12月23日DWB原生实录 · 估计误差4.01cm'),
 ('静态绕箱：PPO / DWB历史配对','materials_static/generated/STATIC_PPO_DWB_HISTORY_4X.mp4','materials_static/generated/STAGE_03.png','12.40秒 · 12月21日两者到达的历史数据回绘'),
 ('原始PPO绕箱新实录','materials_static_native/ppo/OBSERVER_NATIVE_4X.mp4','materials_static_native/ppo/STAGE_02.png','4.10秒 · 12月23日原始V67策略 · 四倍速')]
images=[
 ('系统整体链路','materials_showcase/boards/SYSTEM_CLOSED_LOOP.png'),
 ('本轮证据总览','materials_showcase/boards/EVIDENCE_CONTACT_SHEET.png'),
 ('实际多措辞预览与执行','materials_language/runtime02/RUNTIME_LANGUAGE_RESULTS.png'),
 ('种子布局对照','materials_showcase/boards/SEED_LAYOUT_GALLERY.png'),
 ('LIO / LIVO同输入比较','materials_showcase/boards/LOCALIZATION_SAME_INPUT.png'),
 ('逐项实验覆盖','materials_showcase/experiment_matrix/EXPERIMENT_COVERAGE.png'),
 ('原始静态配对：保留未到达','materials_static_native/original_pair/ORIGINAL_NATIVE_PAIR.png'),
 ('种子3001配对结果','materials_seed/analysis/SEED_3001_PAIR.png')]
links=[('讲解提纲 / PPT选图 / 答辩口径','materials_showcase/讲解提纲与答辩口径.md'),('素材索引与完整边界','素材索引_先读这里.md'),('章节时间与解码验证','materials_showcase/reel_native/CHAPTERS_AND_VERIFICATION.json'),('实验覆盖CSV','materials_showcase/experiment_matrix/EXPERIMENT_COVERAGE.csv'),('定位精度CSV','materials_showcase/localization_sources/accuracy_summary.csv'),('定位轨迹与误差CSV','materials_showcase/localization_sources/trajectory_and_error.csv'),('当前接口与参数摘要','materials_showcase/current_contract/CURRENT_CONTRACT_SUMMARY.json'),('原始归档索引','RAW_ARCHIVE_INDEX.json')]
e=html.escape
v=''.join(f'<article class="card media" data-kind="video"><video controls preload="none" poster="{e(p)}" src="{e(s)}"></video><div><h3>{e(t)}</h3><p>{e(d)}</p><a href="{e(s)}">单独播放 / 保存视频 ↗</a></div></article>'for t,s,p,d in videos)
i=''.join(f'<article class="card" data-kind="image"><a href="{e(s)}"><img loading="lazy" src="{e(s)}" alt="{e(t)}"></a><div><h3>{e(t)}</h3><a href="{e(s)}">打开原尺寸图 ↗</a></div></article>'for t,s in images)
l=''.join(f'<a class="link" href="{e(s)}">{e(t)} ↗</a>'for t,s in links)
doc='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>仓储导航 · 结课展示素材</title><style>
:root{color-scheme:dark}*{box-sizing:border-box}body{margin:0;background:#101c2c;color:#eef4fc;font-family:system-ui,"Noto Sans CJK SC",sans-serif;line-height:1.65}main{max-width:1360px;margin:auto;padding:48px 30px}header{border-bottom:1px solid #33465b;padding-bottom:28px;margin-bottom:28px}.eyebrow{color:#40d4ce;font-size:14px;letter-spacing:.12em}h1{font-size:clamp(30px,4vw,52px);line-height:1.3;margin:14px 0}header p{color:#afbed0;max-width:1000px}.tags span{display:inline-block;padding:4px 12px;margin:4px 7px 4px 0;border:1px solid #405269;border-radius:30px;font-size:13px;color:#b9c9dc}.actions{display:flex;gap:10px;margin:26px 0;flex-wrap:wrap}button{background:#1c2d42;border:1px solid #41576e;border-radius:8px;padding:9px 20px;color:#eef4fc;cursor:pointer}button.active{background:#40d4ce;color:#102630;border-color:#40d4ce}h2{font-size:25px;margin-top:38px}.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:20px}.card{background:#1c2d42;border:1px solid #2c425a;border-radius:12px;overflow:hidden}.card>div{padding:15px 20px 20px}.card img,.card video{display:block;width:100%;aspect-ratio:16/9;object-fit:contain;background:#0b1420}.card h3{font-size:19px;margin:2px 0 8px}.card p{font-size:14px;color:#afbed0;margin:6px 0 12px}a{color:#65e3dd;text-decoration:none}a:hover{text-decoration:underline}.files{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}.link{display:block;background:#1c2d42;border-radius:8px;padding:14px 18px}.note{margin-top:34px;padding:20px 24px;border-left:3px solid #ffad41;background:#1c2d42;color:#c1cddd}.note b{color:#ffad41}.hidden{display:none!important}footer{font-size:13px;color:#93a7bd;padding-top:30px}@media(max-width:750px){main{padding:26px 16px}.grid,.files{grid-template-columns:1fr}}
</style><main><header><div class="eyebrow">结课演示素材 / 2026.12.23</div><h1>仓储语义导航与局部避障</h1><p>先巡场形成语义区域地图，保存后再按语言选择目标，自主规划并到达。局部控制保留DWB基线与PPO接口，用实测案例展示绕箱、封路重规划及当前能力边界。</p><div class="tags"><span>离线可用 · 无外部资源</span><span>视频无声 · 运动片四倍仿真时间</span><span>PNG / SVG / CSV / 来源清单</span></div></header><div class="actions"><button class="active" data-filter="all">全部素材</button><button data-filter="video">只看视频</button><button data-filter="image">PPT选图</button></div><section id="videos"><h2>先播放，再按需选片</h2><div class="grid">'''+v+'''</div></section><section id="images"><h2>PPT可直接使用的图</h2><div class="grid">'''+i+'''</div></section><section><h2>数据、讲解与复现</h2><div class="files">'''+l+'''</div></section><aside class="note"><b>展示口径</b><br>成功和未到达按具体日期与CASE保留。最新静态DWB有末段收敛失败；PPO复杂种子缺测恢复和B/C完整通过仍未解决。定位RMSE附录使用离线真值评分，真值不输入导航或PPO。图中的几何地图是先验，巡场新增的是语义层。</aside><footer>解压素材包后直接打开本文件。点击图片查看原尺寸；对应SVG和来源清单在同目录。视频包含历史数据回绘与原生录像，逐片明确标注。</footer></main><script>document.querySelectorAll('[data-filter]').forEach(b=>b.onclick=()=>{document.querySelectorAll('[data-filter]').forEach(x=>x.classList.toggle('active',x===b));document.querySelectorAll('[data-kind]').forEach(x=>x.classList.toggle('hidden',b.dataset.filter!=='all'&&x.dataset.kind!==b.dataset.filter));document.querySelector('#videos').classList.toggle('hidden',b.dataset.filter==='image');document.querySelector('#images').classList.toggle('hidden',b.dataset.filter==='video')});</script></html>'''
(B/'展示入口.html').write_text(doc)
class Check(HTMLParser):
 def handle_starttag(self,tag,attrs):
  for k,v in attrs:
   if k in ['src','href','poster']:
    assert not v.startswith(('http:','https:','//','file:')),v
    assert (B/v).is_file(),v
Check().feed(doc)
(R/'GALLERY_LINKS_VERIFIED.json').write_text(json.dumps(dict(video_cards=len(videos),image_cards=len(images),data_links=len(links),all_relative_targets_exist=True,no_external_resources=True),indent=2));print('gallery links verified')
