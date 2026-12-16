import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import yaml

SCRIPT=Path(__file__).resolve().parents[2]/'ros2_ws/src/jetbot_semantic_nav/tools/make_visual_map_config.py'


class VisualConfigVocabularyTests(unittest.TestCase):
    def run_fixture(self, corrupt=False):
        with tempfile.TemporaryDirectory()as folder:
            root=Path(folder);vision=root/'vision';(vision/'perception/configs').mkdir(parents=True)
            (vision/'perception/configs/perception.yaml').write_text(yaml.safe_dump(dict(detector=dict(classes=['box']))))
            base=root/'base.json';base.write_text(json.dumps(dict(semantic=dict(topics={}),visualization={})))
            weights=root/'model.pt';weights.write_bytes(b'explicit-test-fixture-not-a-model')
            vocabulary=['box','forklift']
            weights.with_suffix('.manifest.json').write_text(json.dumps(dict(classes=vocabulary,
                sha256='0'*64 if corrupt else hashlib.sha256(weights.read_bytes()).hexdigest())))
            language=root/'language';language.mkdir();(language/'grounding.pt').write_bytes(b'fixture')
            args=[sys.executable,str(SCRIPT),'--base',str(base),'--output',str(root/'out'),
                '--vision-root',str(vision),'--vision-python',sys.executable,'--weights',str(weights),
                '--language-model',str(language),'--language-deps',str(language),'--vision-deps',str(language)]
            result=subprocess.run(args,capture_output=True,text=True)
            if corrupt:
                self.assertNotEqual(result.returncode,0);self.assertFalse((root/'out').exists())
            else:
                self.assertEqual(result.returncode,0,result.stderr)
                config=yaml.safe_load((root/'out/VISION_CORE.yaml').read_text())
                self.assertEqual(config['detector']['classes'],vocabulary)

    def test_new_model_vocabulary_replaces_legacy_whitelist(self):self.run_fixture()
    def test_modified_checkpoint_is_rejected_before_output(self):self.run_fixture(corrupt=True)


if __name__=='__main__':unittest.main()
