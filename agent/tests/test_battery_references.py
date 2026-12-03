import unittest
from agent.battery_references import REFERENCES,reference_image,reference_pair
from battery_task import BatteryTask,DEFAULT_RECOGNITION_PROFILES

class ReferenceTests(unittest.TestCase):
    def test_saved_frames_crop_to_reviewed_battery_regions(self):
        self.assertEqual(len(REFERENCES),6)
        for identity,row in REFERENCES.items():
            image=reference_image(identity)
            self.assertEqual(image.size,(row['box'][2]-row['box'][0],row['box'][3]-row['box'][1]))
        with self.assertRaises(ValueError):reference_image('../../other')

    def test_demoday_uses_new_prompts_and_distinct_camera_tasks(self):
        original=DEFAULT_RECOGNITION_PROFILES['battery']
        demo=BatteryTask._recognition_profile(DEFAULT_RECOGNITION_PROFILES['demoday'])
        for key in ('dino_prompt','qwen_task'):self.assertEqual(demo[key],original[key])
        cameras=demo['camera_profiles']
        self.assertEqual(cameras['d435']['dino_prompt'],'battery pack . rectangular battery pack with a handle .')
        self.assertEqual(set(cameras),{'d435','d405'})
        self.assertEqual(cameras['d435']['dino_prompt'],cameras['d405']['dino_prompt'])
        self.assertNotEqual(cameras['d435']['qwen_task'],cameras['d405']['qwen_task'])
        for camera,p in cameras.items():
            self.assertIn(camera.upper(),p['qwen_task'])
            self.assertIn('完整场景',p['qwen_task']);self.assertIn('电池局部',p['qwen_task'])
            self.assertNotIn('无人机',p['qwen_task'])
            self.assertEqual(p['reference_images'],['demoday-'+camera+'-first'])
        self.assertIn('无人机',original['qwen_task'])
        expected=['demoday-d435-first','demoday-d405-first']
        self.assertEqual(demo['reference_images'],{'first':expected,'reobserve':expected})
        self.assertEqual(original['reference_images']['first'],['d405-01','d405-03'])

    def test_camera_profiles_roundtrip_and_reject_invalid_or_nested_maps(self):
        import copy
        demo=copy.deepcopy(DEFAULT_RECOGNITION_PROFILES['demoday'])
        demo['id']='custom-demo'
        self.assertEqual(BatteryTask._recognition_profile(demo),demo)
        for invalid in ({'d435':demo['camera_profiles']['d435']},
                        {'d435':demo,'d405':demo['camera_profiles']['d405']},
                        {'d435':None,'d405':demo['camera_profiles']['d405']}):
            with self.assertRaises(ValueError):BatteryTask._recognition_profile(demo|{'camera_profiles':invalid})

    def test_reference_pair_preserves_full_frame_and_exact_battery_crop(self):
        for camera in ('d435','d405'):
            identity='demoday-'+camera+'-first'
            scene,crop=reference_pair(identity)
            self.assertEqual(scene.size,(640,480))
            self.assertEqual(crop.tobytes(),reference_image(identity).tobytes())
            self.assertEqual(scene.crop(REFERENCES[identity]['box']).tobytes(),crop.tobytes())
            self.assertIn('REFERENCE full scene',scene.info['qwen_reference_label'])
            self.assertIn('REFERENCE battery crop',crop.info['qwen_reference_label'])
            for im in (scene,crop):
                self.assertEqual(im.convert('L').convert('RGB').info['qwen_reference_label'],im.info['qwen_reference_label'])
        self.assertEqual(REFERENCES['demoday-d435-first']['label'],'demoday · D435 · 首次观察')
        self.assertEqual(REFERENCES['demoday-d405-first']['label'],'demoday · D405 · 近处观察')

    def test_old_camera_stage_fields_load_as_one_list_without_losing_selections(self):
        import copy
        demo=copy.deepcopy(DEFAULT_RECOGNITION_PROFILES['demoday'])
        demo['camera_profiles']['d405']['reference_images']={
            'first':['demoday-d405-first'],'reobserve':['demoday-d405-first','d405-02']}
        result=BatteryTask._recognition_profile(demo)
        self.assertEqual(result['camera_profiles']['d405']['reference_images'],['demoday-d405-first','d405-02'])
        self.assertEqual(result['reference_images'],demo['reference_images'])
        for bad in ([],['../../other'],['demoday-d405-first']*2):
            demo['camera_profiles']['d405']['reference_images']=bad
            with self.assertRaises(ValueError):BatteryTask._recognition_profile(demo)

    def test_reference_ids_roundtrip_and_reject_unknown_paths(self):
        profile=DEFAULT_RECOGNITION_PROFILES['battery']
        self.assertEqual(BatteryTask._recognition_profile(profile)['reference_images'],profile['reference_images'])
        for invalid in ({'first':['../../other'],'reobserve':['d405-04']},
                        {'first':[],'reobserve':['d405-04']},
                        {'first':[{}],'reobserve':['d405-04']}):
            with self.assertRaises(ValueError):BatteryTask._recognition_profile(profile|{'reference_images':invalid})
