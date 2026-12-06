import json
import tempfile
import unittest
import subprocess
import sys
from pathlib import Path
from navigation_route import RouteMailbox, RouteRelay


class RouteRelayTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);self.sent=[]
        self.view=dict(route=dict(available=True,definition=dict(route_id='route'),status='待开始 0/2'))
        self.box=RouteMailbox(self.root,lambda:self.view)
        self.relay=RouteRelay(self.root)
        self.relay.available=lambda:True
        self.relay.definition=dict(route_id='route')
        self.relay.publish=lambda action:self.sent.append(action)

    def test_route_commands_once_and_changed_route_rejected(self):
        self.box.command('start','one','route');self.relay.tick();self.relay.tick()
        self.assertEqual(self.sent,['start'])
        self.assertEqual(self.box.receipt('one')['status'],'published')
        self.box.command('start','changed','other');self.relay.tick()
        self.assertEqual(self.box.receipt('changed')['status'],'rejected')
        self.assertEqual(self.sent,['start'])
        self.box.command('clear','cancel');self.relay.tick()
        self.assertEqual(self.sent,['start','clear'])

    def test_observer_module_imports_without_web_agent_pythonpath(self):
        source=str(Path(__file__).resolve().parents[1]/'src')
        subprocess.run([sys.executable,'-I','-c',
            'import sys;sys.path.insert(0,'+repr(source)+');import navigation_route'],check=True)

    def test_stop_preserves_definition_and_saved_load_uses_compare_and_swap(self):
        from types import SimpleNamespace
        edits=[]
        self.relay.edit_pub=SimpleNamespace(publish=lambda msg:edits.append(json.loads(msg.data)))
        self.relay.string=lambda **kw:SimpleNamespace(**kw)
        saved=dict(schema_version=2,route_id='saved',map_id='map',points=[])
        before=dict(self.relay.definition)
        self.box.command('stop','stop','route');self.relay.tick()
        self.assertEqual(self.sent,['stop'])
        self.assertEqual(self.relay.definition,before)
        self.box.command('load','load','route',expected_definition=before,definition=saved)
        self.relay.tick()
        self.assertEqual(edits,[dict(action='replace_if_unchanged',expected_definition=before,definition=saved)])
        self.box.command('load','stale','route',expected_definition=dict(route_id='other'),definition=saved)
        self.relay.tick()
        self.assertEqual(self.box.receipt('stale')['status'],'rejected')
        self.assertEqual(len(edits),1)

    def test_restart_does_not_replay_pending_start_and_stale_observer_cannot_queue_motion(self):
        self.box.command('start','pending','route')
        restarted=RouteRelay(self.root);restarted.available=lambda:True
        restarted.publish=lambda action:self.sent.append(action)
        restarted.tick();self.assertEqual(self.sent,[])
        self.view.clear()
        with self.assertRaises(ValueError):self.box.command('start','offline','route')
        self.assertEqual(json.loads((self.root/'navigation-command.json').read_text())['request_id'],'pending')
