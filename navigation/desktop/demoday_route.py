"""Validate and load the saved DemoDay route for the desktop launcher."""
import json
import sys
import threading
import time
import uuid
from pathlib import Path
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'web/src'), str(ROOT / 'navigation/polarbear_adapt')]

from chassis_placement import load_taught_dock
from mission_route import MissionRoute
from navigation_route import RouteMailbox
from navigation_session import NavigationSession
from navigation_view import STATE_FILE, read_snapshot
from route_readiness import route_readiness


def check(map_id, route_path, dock_path):
    try:
        with urlopen('http://127.0.0.1:9983/api/state', timeout=3) as response:
            state = json.load(response)
    except OSError as error:
        raise ValueError('9983 尚未就绪，请先运行 ARX 一键启动与自检。') from error
    if state.get('chassis_active') is not False or state.get('competition_reserved') is not False:
        raise ValueError('当前控制未空闲，请先结束任务并停车。')

    route = MissionRoute(map_id)
    route.load(json.loads(route_path.read_text(encoding='utf-8')))
    if not route_readiness(route.definition(), state='draft', running=False, index=0)['competition_config_valid']:
        raise ValueError('DemoDay 正式路线必须依次包含 T1、T2。')
    if load_taught_dock(dock_path)['map_id'] != map_id:
        raise ValueError('DemoDay 入仓示教与正式地图不匹配。')


def load(map_id, route_path):
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        view = read_snapshot()
        route = view.get('route') or {}
        if (route.get('available') and (view.get('pose') or {}).get('valid')
                and route.get('definition', {}).get('map_id') == map_id):
            break
        time.sleep(.2)
    else:
        raise ValueError('DemoDay 地图定位或路线接口未就绪。')

    mailbox = RouteMailbox(STATE_FILE.parent, read_snapshot)
    session = NavigationSession(None, mailbox, demoday_route=route_path)
    session.load_demoday_route('desktop-' + uuid.uuid4().hex, threading.Event())


if __name__ == '__main__':
    action, map_id = sys.argv[1:]
    route_path = Path.home() / '129-lab-demo-route.json'
    try:
        if action == 'check':
            check(map_id, route_path, Path.home() / '129-lab-demo-dock.json')
        elif action == 'load':
            load(map_id, route_path)
        else:
            raise ValueError('未知的 DemoDay 启动操作。')
    except (OSError, ValueError) as error:
        sys.exit(f'DemoDay 启动未完成\n{error}')
