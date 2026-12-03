"""Mock-only check of Demo Day controls and the grasp page's log sidebar."""
import argparse
import copy
import json
import mimetypes
import time
from pathlib import Path

from playwright.sync_api import sync_playwright


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    public = Path(__file__).resolve().parents[1] / 'public'
    profile = dict(id='handle', name='比赛当前把手方案', dino_prompt='battery pull handle .',
                   qwen_task='比赛当前 Qwen 提示词')
    settings = dict(vision_mode='plan_f', lift_target_rad=12.52, observer_z_mm=700.5,
                    recognition_profile=profile, recognition_profiles=[profile],
                    selected_recognition_profile_id='handle', reference_catalog=[])
    execution = dict(status='idle', available=True, command_epoch=12, settings=settings, logs=[])
    sent, errors = [], []

    def route(request):
        suffix = request.request.url.removeprefix('http://grasp.test/').split('?')[0]
        if suffix == 'api/battery-task':
            if request.request.method == 'POST':
                data = request.request.post_data_json
                sent.append(data)
                if data['action'] == 'cancel':
                    execution.update(status='cancelled', available=True, settings=settings)
                elif data['action']=='save_recognition_profile':
                    settings.update(recognition_profile=data['profile'],recognition_profiles=[data['profile']],
                                    selected_recognition_profile_id=data['profile']['id'])
                    execution['settings']=settings
                else:
                    assert data['action'] in ('start', 'start_fast', 'start_demoday'), data
                    assert data['expected_epoch'] == 12 and data['environment_clear'] is True
                    execution.update(status='running', available=False,
                        run_id='demo-run', settings=dict(settings, **{
                            'vision_mode': data['vision_mode'],
                            'pickup_flow': 'demoday' if data['action'] == 'start_demoday' else 'fast_plan_f' if data['action'] == 'start_fast' else None}),
                        logs=[dict(time=time.time(), event='backend_request', data=dict(operation='demo-fixture'))])
            return request.fulfill(json=copy.deepcopy(execution))
        if suffix == 'api/battery-task/result':
            return request.fulfill(json=dict(run_id='demo-run', revision='r1',
                observations=dict(
                    d435=dict(camera='d435',status='localized',location=dict(surface_base_mm=[1,2,3]),
                              recognition=dict(overlay='/grasp-reference/demoday-d435-first.png')),
                    head=dict(camera='d405',status='localized',location=dict(surface_base_mm=[4,5,6]),
                              recognition=dict(overlay='/grasp-reference/demoday-d405-first.png')),
                    d405=dict(camera='d405',status='localized',location=dict(surface_base_mm=[4,5,6]),
                              recognition=dict(overlay='/grasp-reference/demoday-d405-first.png'))),
                tool_results=[dict(name='observe_battery', ok=True, data=dict(status='localized'))]))
        if suffix in ('camera-live/d435.json', 'camera-live/d405.json'):
            return request.fulfill(json=dict(state='offline'))
        target = (public / suffix).resolve()
        if target.is_relative_to(public.resolve()) and target.is_file():
            return request.fulfill(body=target.read_bytes(), content_type=mimetypes.guess_type(target)[0] or 'text/plain')
        raise AssertionError('Unexpected request: ' + suffix)

    with sync_playwright() as p:
        browser = p.chromium.launch(channel='msedge', headless=True)
        page = browser.new_page(viewport=dict(width=1920, height=1080))
        page.on('pageerror', lambda error: errors.append(str(error)))
        page.route('**/*', route)
        page.goto('http://grasp.test/grasp-integration.html')
        page.wait_for_function("document.getElementById('lift-target-rad').value === '12.52'")
        page.locator('#head[src]').wait_for()
        assert page.locator('#head').get_attribute('src')=='/grasp-reference/demoday-d435-first.png'
        assert page.locator('#recognition').get_attribute('src')=='/grasp-reference/demoday-d405-first.png'
        assert sent == []
        page.locator('#flow-demoday').check()
        page.locator('#stable-settings').evaluate('(el) => el.open = true')
        assert page.locator('#stable-settings > summary').inner_text() == '参数设置'
        assert page.locator('#lift-target-rad').is_visible()
        assert page.locator('#observer-z-setting').is_hidden()
        assert page.locator('#lift-target-rad').input_value() == '5.52'
        assert page.locator('#vision-mode-setting').is_hidden()
        assert page.locator('#plan-c-settings').is_hidden()
        assert page.locator('.recognition-manager').is_visible()
        assert page.locator('#qwen-task').input_value() == profile['qwen_task']
        assert page.locator('#dino-prompt').input_value() == profile['dino_prompt']
        assert page.locator('#execute').inner_text() == '启动 demoday'
        assert page.locator('#execute').is_disabled()
        content = page.locator('.grasp-content').bounding_box()
        sidebar = page.locator('.grasp-sidebar').bounding_box()
        assert sidebar['x'] >= content['x'] + content['width']
        assert abs(sidebar['y'] - content['y']) < 2
        assert page.locator('.grasp-sidebar #tool-results').count() == 1
        assert page.locator('.grasp-sidebar #execution-log').count() == 1
        page.screenshot(path=str(args.output / 'grasp-demoday-desktop.png'))
        page.reload()
        page.wait_for_function("document.getElementById('lift-target-rad').value === '5.52'")
        assert page.locator('#flow-demoday').is_checked()
        page.locator('#stable-settings').evaluate('(el) => el.open = true')
        # Hidden legacy controls cannot change the Demo Day plan or block its start.
        page.locator('#vision-mode').select_option('fixed', force=True)
        page.locator('#plan-c-lift-target-rad').evaluate('(el) => el.value = 0')
        page.locator('#environment-clear').check()
        page.locator('#execute').click()
        page.wait_for_function("!document.getElementById('stop-task').disabled")
        assert page.locator('#flow-demoday').is_checked()
        assert page.locator('#flow-switch').evaluate('(el) => el.disabled')
        assert sent[0]['action'] == 'start_demoday' and sent[0]['vision_mode'] == 'plan_f'
        assert sent[0]['recognition_profile'] == profile
        assert sent[0]['lift_target_rad'] == 5.52 and sent[0]['observer_z_mm'] == 700.5
        assert 'plan_c_lift_target_rad' not in sent[0]
        page.wait_for_function("document.getElementById('execution-log').textContent.includes('demo-fixture')")
        page.locator('#stop-task').click()
        page.wait_for_function("!document.getElementById('flow-switch').disabled")
        page.locator('#flow-stable').check()
        assert page.locator('#lift-target-rad').input_value() == '12.52'
        assert page.locator('#observer-z-mm').is_visible()
        assert page.locator('#vision-mode-setting').is_visible()
        assert page.locator('#plan-c-settings').is_visible()
        page.locator('#vision-mode').select_option('d435')
        page.locator('#execute').click()
        page.wait_for_function("!document.getElementById('stop-task').disabled")
        assert sent[-1]['action'] == 'start' and sent[-1]['vision_mode'] == 'd435'
        page.locator('#stop-task').click()
        page.wait_for_function("!document.getElementById('flow-switch').disabled")
        page.locator('#flow-fast').check()
        assert page.locator('#stable-settings').is_hidden()
        page.locator('#execute').click()
        page.wait_for_function("!document.getElementById('stop-task').disabled")
        assert sent[-1]['action'] == 'start_fast' and sent[-1]['vision_mode'] == 'plan_f'
        page.locator('#stop-task').click()
        page.wait_for_function("!document.getElementById('flow-switch').disabled")
        page.locator('#flow-demoday').check()
        page.locator('#stable-settings').evaluate('(el) => el.open = true')
        for width in (1360, 900, 390):
            page.set_viewport_size(dict(width=width, height=900))
            assert page.evaluate('document.documentElement.scrollWidth <= innerWidth'), width
        page.screenshot(path=str(args.output / 'grasp-demoday-mobile.png'))
        # Both camera tasks survive editing, camera switching, save/reload and start.
        cameras={camera:dict(id='demoday-'+camera,name=camera,dino_prompt='battery pack .',
                            qwen_task=camera+' task',reference_images=['demoday-'+camera+'-first'])
                 for camera in ('d435','d405')}
        demo=dict(id='demoday',name='demoday',dino_prompt='legacy dino',
                  qwen_task='legacy task',camera_profiles=cameras)
        catalog=[dict(id='demoday-'+camera+'-first',label=camera,
                      url='grasp-reference/demoday-'+camera+'-first.png') for camera in ('d435','d405')]
        settings.update(recognition_profile=demo,recognition_profiles=[demo],selected_recognition_profile_id='demoday',reference_catalog=catalog)
        page.set_viewport_size(dict(width=1920,height=1080));page.reload()
        page.wait_for_function("document.getElementById('qwen-task').value === 'd435 task'")
        page.locator('#stable-settings').evaluate('(el) => el.open = true')
        assert page.locator('#recognition-camera-setting').is_visible()
        assert page.locator('#reference-first-title').inner_text()=='D435 参考图（可多选）'
        assert page.locator('#reference-reobserve-setting').is_hidden()
        assert page.locator('#reference-first option:checked').get_attribute('value')=='demoday-d435-first'
        page.locator('#qwen-task').fill('d435 edited')
        page.locator('#recognition-camera').select_option('d405')
        assert page.locator('#qwen-task').input_value()=='d405 task'
        assert page.locator('#reference-first-title').inner_text()=='D405 参考图（可多选）'
        assert page.locator('#reference-reobserve-setting').is_hidden()
        assert page.locator('#reference-first option:checked').get_attribute('value')=='demoday-d405-first'
        page.locator('#qwen-task').fill('d405 edited')
        page.locator('#recognition-camera').select_option('d435')
        assert page.locator('#qwen-task').input_value()=='d435 edited'
        page.locator('#save-recognition-profile').click()
        page.wait_for_function("document.getElementById('recognition-profile').value.startsWith('custom-')")
        saved=sent[-1]['profile']
        assert saved['camera_profiles']['d435']['qwen_task']=='d435 edited'
        assert saved['camera_profiles']['d405']['qwen_task']=='d405 edited'
        for camera in cameras:
            assert saved['camera_profiles'][camera]['reference_images']==['demoday-'+camera+'-first']
        page.reload()
        page.wait_for_function("document.getElementById('qwen-task').value === 'd435 edited'")
        page.locator('#stable-settings').evaluate('(el) => el.open = true')
        page.locator('#flow-stable').check()
        assert page.locator('#recognition-camera-setting').is_hidden()
        assert page.locator('#reference-reobserve-setting').is_visible()
        assert page.locator('#reference-first-title').inner_text()=='首次观察参考图（可多选）'
        assert page.locator('#qwen-task').input_value()=='legacy task'
        page.locator('#flow-demoday').check()
        assert page.locator('#qwen-task').input_value()=='d435 edited'
        page.locator('#environment-clear').check();page.locator('#execute').click()
        page.wait_for_function("!document.getElementById('stop-task').disabled")
        assert sent[-1]['recognition_profile']==saved
        assert page.locator('#recognition-camera').is_disabled()
        page.screenshot(path=str(args.output/'grasp-demoday-camera-tasks.png'))
        assert not errors, errors
        browser.close()
    print(json.dumps(dict(browser_errors=errors, mocked_actions=len(sent),
        demoday_reuses_competition_settings=True, original_modes=True, sidebar=True)))


if __name__ == '__main__':
    main()
