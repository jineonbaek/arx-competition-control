import unittest
from agent.battery_references import REFERENCES,reference_image
from battery_task import BatteryTask,DEFAULT_RECOGNITION_PROFILES

class ReferenceTests(unittest.TestCase):
    def test_saved_frames_crop_to_reviewed_battery_regions(self):
        self.assertEqual(len(REFERENCES),6)
        for identity,row in REFERENCES.items():
            image=reference_image(identity)
            self.assertEqual(image.size,(row['box'][2]-row['box'][0],row['box'][3]-row['box'][1]))
        with self.assertRaises(ValueError):reference_image('../../other')

    def test_demoday_uses_only_new_frames_and_keeps_current_battery_prompts(self):
        original=DEFAULT_RECOGNITION_PROFILES['battery']
        demo=BatteryTask._recognition_profile(DEFAULT_RECOGNITION_PROFILES['demoday'])
        for key in ('dino_prompt','qwen_task'):
            self.assertEqual(demo[key],original[key])
        expected=['demoday-d435-first','demoday-d405-first']
        self.assertEqual(demo['reference_images'],{'first':expected,'reobserve':expected})
        self.assertEqual(original['reference_images']['first'],['d405-01','d405-03'])

    def test_reference_ids_roundtrip_and_reject_unknown_paths(self):
        profile=DEFAULT_RECOGNITION_PROFILES['battery']
        self.assertEqual(BatteryTask._recognition_profile(profile)['reference_images'],profile['reference_images'])
        for invalid in ({'first':['../../other'],'reobserve':['d405-04']},
                        {'first':[],'reobserve':['d405-04']},
                        {'first':[{}],'reobserve':['d405-04']}):
            with self.assertRaises(ValueError):BatteryTask._recognition_profile(profile|{'reference_images':invalid})
