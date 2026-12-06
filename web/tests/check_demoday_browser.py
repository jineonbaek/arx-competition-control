"""Demo Day page integration check. All requests are mocked; no robot motion."""
import argparse
import base64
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
    assert 'href="129demoday.html"' in (public / 'index.html').read_text(encoding='utf-8')
    task = dict(status='idle', can_start=True, can_continue=False, control_owned=False,
                command_epoch=12, phase='pick', reason='',
                tasks=[dict(id='pick', label='抓取并抽出电池', status='pending', connected=True)],
                logs=[], placement_mode=dict(selected='lidar_special_point', can_change=True,
                    options=[dict(value='lidar_special_point', description='底盘入仓')]))
    sent, errors = [], []
    offline = False
    pixel = base64.b64decode('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+aRekAAAAASUVORK5CYII=')

    def route(request):
        suffix = request.request.url.removeprefix('http://demo.test/').split('?')[0]
        if suffix == 'api/navigation-view':
            body = dict(competition=task, map=None if offline else dict(width=20, height=20,
                resolution=.1, origin=[0, 0, 0], frame='map', runs=[0, 400]),
                pose=None if offline else dict(valid=True, x=1, y=1, yaw=0, age_s=.1), path=None)
            return request.fulfill(json=body)
        if suffix == 'api/competition-task':
            data = request.request.post_data_json
            sent.append(data)
            assert data['request_id']
            if data['action'] == 'start':
                assert data['expected_epoch'] == 12 and data['environment_clear'] is True
                assert data['mode'] == 'fast'
                task.update(status='running', can_start=False, control_owned=True)
                task['tasks'][0]['status'] = 'running'
            elif data['action'] == 'stop':
                task.update(status='paused', control_owned=False, can_continue=True)
            elif data['action'] == 'continue':
                assert data['expected_epoch'] == 12 and data['environment_clear'] is True
                task.update(status='needs_attention', reason='测试失败日志：等待反馈',
                            logs=[dict(time=time.time(), event='competition_needs_attention', detail='测试失败日志')])
                task['tasks'][0]['status'] = 'failed'
            else:
                raise AssertionError(data)
            return request.fulfill(json=task)
        if suffix == 'api/battery-task/result':
            return request.fulfill(json=dict(run_id='demo-fixture', revision='r1',
                observations=dict(head=dict(status='localized', location=dict(surface_base_mm=[4, 5, 6]),
                    recognition=dict(overlay='/fixture/d405.png')),
                    d435=dict(status='localized', location=dict(surface_base_mm=[1, 2, 3]),
                    recognition=dict(overlay='/fixture/d435.png')),
                    d405=dict(status='localized', location=dict(surface_base_mm=[4, 5, 6]),
                    recognition=dict(overlay='/fixture/d405.png')))))
        if suffix == 'api/battery-task':
            return request.fulfill(json=dict(status='idle',phase='observer_execute',logs=[
                dict(time=time.time(),event='demoday_observer',data=dict(name='D405 observation fixture'))]))
        if suffix in ('camera-live/d435.json', 'camera-live/d405.json'):
            return request.fulfill(headers={'Date': time.strftime('%a, %d %b %Y %H:%M:%S GMT', time.gmtime())},
                json=dict(state='online', captured_at=time.time() - (30 if offline else 0)))
        if suffix.startswith(('camera-live/', 'fixture/')):
            return request.fulfill(body=pixel, content_type='image/png')
        target = (public / suffix).resolve()
        if target.is_relative_to(public.resolve()) and target.is_file():
            return request.fulfill(body=target.read_bytes(), content_type=mimetypes.guess_type(target)[0] or 'text/plain')
        raise AssertionError('Unexpected request: ' + suffix)

    with sync_playwright() as p:
        browser = p.chromium.launch(channel='msedge', headless=True)
        page = browser.new_page(viewport=dict(width=1920, height=1080))
        page.on('pageerror', lambda error: errors.append(str(error)))
        page.route('**/*', route)
        page.goto('http://demo.test/129demoday.html')
        page.locator('#head[src]').wait_for()
        page.locator('#recognition[src]').wait_for()
        page.locator('#d435-live[src]').wait_for()
        page.locator('#d405-live[src]').wait_for()
        page.get_by_text('等待比赛', exact=True).wait_for()
        assert sent == []
        assert page.locator('#competition-start').is_disabled()
        boxes = [page.locator(selector).bounding_box() for selector in
                 ('.camera-column:nth-child(1)', '.camera-column:nth-child(2)', '.map-panel', 'aside')]
        assert len({round(box['y']) for box in boxes}) == 1
        assert all(boxes[i]['x'] + boxes[i]['width'] <= boxes[i+1]['x'] for i in range(3))
        assert page.locator('#head').get_attribute('src') == '/fixture/d435.png'
        assert page.locator('#recognition').get_attribute('src') == '/fixture/d405.png'
        assert page.locator('#empty').is_hidden()
        assert page.locator('details').evaluate_all('(items) => items.every(el => el.open)')
        page.wait_for_function("document.getElementById('execution-log').textContent.includes('D405 observation fixture')")
        assert 'D405' in page.locator('#grasp-phase').inner_text()
        page.locator('#competition-mode').select_option('fast')
        page.locator('#environment-clear').check()
        page.get_by_role('button', name='开始任务', exact=True).click()
        page.get_by_text('比赛运行中', exact=True).wait_for()
        page.get_by_role('button', name='停止任务', exact=True).click()
        page.get_by_text('已停止，可检查后继续', exact=True).wait_for()
        page.get_by_role('button', name='检查并继续', exact=True).click()
        page.locator('#task-logs li').wait_for()
        assert '测试失败日志' in page.locator('#reason').inner_text()
        assert '测试失败日志' in page.locator('#task-logs').inner_text()
        assert [item['action'] for item in sent] == ['start', 'stop', 'continue']
        assert len({item['request_id'] for item in sent}) == 3
        page.screenshot(path=str(args.output / 'demoday-desktop.png'), full_page=True)
        offline = True
        page.wait_for_function("document.getElementById('d435-live').hidden && document.getElementById('d405-live').hidden && !document.getElementById('empty').hidden")
        assert '离线或过期' in page.locator('#d435-live-status').inner_text()
        assert '离线或过期' in page.locator('#d405-live-status').inner_text()
        page.screenshot(path=str(args.output / 'demoday-disconnected.png'), full_page=True)
        for width in (1360, 900, 390):
            page.set_viewport_size(dict(width=width, height=900))
            assert page.evaluate('document.documentElement.scrollWidth <= innerWidth'), width
        page.screenshot(path=str(args.output / 'demoday-mobile.png'), full_page=True)
        assert not errors, errors
        browser.close()
    print(json.dumps(dict(browser_errors=errors, mocked_actions=len(sent), four_columns=True,
                          camera_and_recognition=True, missing_map_and_stale_cameras=True)))


if __name__ == '__main__':
    main()
