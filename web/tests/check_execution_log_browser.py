"""Replay polling on both pages; verify reading, selection and HTTP clipboard fallback."""
import argparse
import copy
import json
import mimetypes
from pathlib import Path
from playwright.sync_api import sync_playwright,expect

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    public=Path(__file__).resolve().parents[1]/'public'
    errors,writes=[],[]
    with sync_playwright() as p:
        browser=p.chromium.launch(channel='msedge',headless=True)
        for name in ('grasp-integration','129demoday'):
            logs=[dict(time=1796309350+i,event='tool_result',data=dict(name='fixture step '+str(i))) for i in range(60)]
            task=dict(run_id='log-test',status='idle',available=False,command_epoch=0,phase='idle',logs=logs,
                settings=dict(vision_mode='plan_f',lift_target_rad=12.52,observer_z_mm=700.5,
                    recognition_profile=dict(id='handle',name='fixture',dino_prompt='battery .',qwen_task='fixture'),
                    recognition_profiles=[],reference_catalog=[]))
            def route(r):
                if r.request.method!='GET':writes.append(r.request.url);return r.abort()
                suffix=r.request.url.removeprefix('http://log.test/').split('?')[0]
                if suffix=='api/battery-task':return r.fulfill(json=copy.deepcopy(task))
                if suffix=='api/battery-task/result':return r.fulfill(json={'unchanged':True})
                if suffix=='api/navigation-view':return r.fulfill(json=dict(map=None,pose=None,path=None,
                    competition=dict(status='idle',can_start=False,can_continue=False,control_owned=False,
                        tasks=[],logs=[],command_epoch=0)))
                if suffix.startswith('camera-live/'):return r.fulfill(json={'state':'offline'})
                target=(public/suffix).resolve()
                if target.is_relative_to(public.resolve()) and target.is_file():
                    return r.fulfill(body=target.read_bytes(),content_type=mimetypes.guess_type(target)[0] or 'text/plain')
                raise AssertionError(suffix)
            page=browser.new_page(viewport={'width':1920,'height':1080})
            page.on('pageerror',lambda e:errors.append(str(e)));page.route('**/*',route)
            page.goto('http://log.test/'+name+'.html')
            log=page.locator('#execution-log');expect(log.locator('li')).to_have_count(60)
            log.evaluate('(el)=>el.scrollTop=0')
            page.wait_for_timeout(1300)
            assert log.evaluate('(el)=>el.scrollTop')<2,'Polling pulled the log back to the bottom: '+name
            log.evaluate('''el=>{const range=document.createRange();range.selectNodeContents(el.children[2]);
                const s=getSelection();s.removeAllRanges();s.addRange(range);window.logSelection=s.toString();
                window.firstLogNode=el.children[0];}''')
            page.wait_for_timeout(1300)
            assert page.evaluate('getSelection().toString()===window.logSelection')
            assert log.evaluate('(el)=>el.children[0]===window.firstLogNode')
            logs.append(dict(time=1796309500,event='battery_flow',data=dict(status='needs_attention',reason='fixture final reason')))
            expect(log.locator('li')).to_have_count(61)
            assert log.evaluate('(el)=>el.scrollTop')<2
            assert page.evaluate('getSelection().toString()===window.logSelection')
            page.evaluate('getSelection().removeAllRanges()')
            log.evaluate('(el)=>el.scrollTop=el.scrollHeight')
            logs.append(dict(time=1796309501,event='tool_result',data=dict(name='fixture final step')))
            expect(log.locator('li')).to_have_count(62)
            assert log.evaluate('(el)=>el.scrollHeight-el.clientHeight-el.scrollTop')<2
            assert not page.evaluate('isSecureContext')
            page.evaluate("document.execCommand=(command)=>{window.copiedLog=document.activeElement.value;return command==='copy';}")
            page.locator('#copy-execution-log').click()
            expect(page.locator('#copy-execution-log')).to_have_text('已复制')
            copied=page.evaluate('window.copiedLog')
            assert 'fixture step 0' in copied and 'fixture final step' in copied
            assert len(copied.splitlines())==62
            assert page.locator('textarea.log-copy-buffer').count()==0
            page.screenshot(path=str(args.output/(name+'-logs.png')))
            page.close()
        browser.close()
    assert not errors,errors
    assert not writes,writes
    print(json.dumps(dict(pages=2,polling_preserves_scroll=True,selection_preserved=True,
        append_follows_only_at_bottom=True,http_clipboard_fallback=True,browser_errors=errors,write_requests=writes)))

if __name__=='__main__':main()
