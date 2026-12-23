from pathlib import Path
import json,shutil
r=Path('/home/admin/jetbot-warehouse/vision_map_20261216_01');d=r/'persistent02';d.mkdir();shutil.copytree(r/'persistent01/runtime',d/'runtime')
shutil.copy(r/'repo/isaac_sim/jetbot_fastlivo/run_sim.py',d/'runtime/run_sim.py');shutil.copy(r/'repo/ros2_ws/src/jetbot_semantic_nav/jetbot_semantic_nav/surface_mapper.py',d/'runtime/jetbot_semantic_nav/surface_mapper.py')
c=json.loads((r/'persistent01/survey.json').read_text());c['visualization']['viewport_size']=[640,360];c['surface_mapping']['max_observation_hz']=2.;c['scope']='Same 67m closed survey retry; 640x360 display only, mapping 2Hz simulation; native RGB-D/lidar/IMU and all watchdogs unchanged'
(d/'survey.json').write_text(json.dumps(c,indent=2))
for source,target in [('run_region_survey.py','run_region_survey02.py'),('run_region_reload.py','run_region_reload02.py')]:
 s=(Path('/tmp')/source).read_text().replace("r/'persistent01'","r/'persistent02'").replace('region_survey_20261216_01','region_survey_20261216_02').replace('region_reload_20261216_01','region_reload_20261216_02');(Path('/tmp')/target).write_text(s)
