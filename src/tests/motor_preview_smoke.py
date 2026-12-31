"""Offline browser regression for the motor preview. Run with Python Playwright + Chromium."""
import pathlib, re, shutil, os
from playwright.sync_api import sync_playwright

ui = pathlib.Path(__file__).resolve().parents[1] / 'ui'

def control(name, value, kind='text', **meta):
    return dict(name=name, value=value, type=kind, **meta)

def module(name, kind, role='generic', controls=(), children=(), **meta):
    return dict(name=name, type=kind, role=role, enabled=True, controls=list(controls), children=list(children), **meta)

def rotary(name, position, reference='Referenced'):
    return module(name, 'RotaryLayout', 'motorlayout', [control('position', str(position), 'display'), control('positionStatus', reference, 'display'), control('continuousRotation', True, 'bool'), control('minAngleDeg', -180, 'int16'), control('maxAngleDeg', 180, 'int16'), control('indexSwitch', 'Released', 'display')])

def linear(name, position):
    return module(name, 'LinearMotorLayout', 'motorlayout', [control('position', str(position), 'display'), control('positionStatus', 'Referenced', 'display'), control('travelDistanceMm', 100, 'uint16'), control('softLimitMm', 40, 'uint16'), control('minEndSwitch', 'Released', 'display'), control('maxEndSwitch', 'Released', 'display')])

def driver(name, layout):
    return module(name, 'MotorDriver', 'motordriver', [control('layout', layout, hidden=True), control('state', 'Idle', 'display')])

def layer(name, layout, drivers, controller):
    keys = ['masterDriverName', 'slaveDriverName', 'thirdDriverName']
    return module(name, 'KinLayer', 'kinematicslayer', [control('layoutName', layout, hidden=True), *[control(key, driver, hidden=True) for key, driver in zip(keys, drivers)]], [controller])

clock = module('Clock', 'Watchtower', 'kinematics', [control('clock','12:34:56','display'),control('status','Gravity: swinging','display'),control('activeProgram','Gravity','display')])
pair = module('PairController','MasterSlave','kinematics',[control('status','Moving','display'),control('activeProgram','Crazy','display'),control('commonTravelMm','-17.498 .. 22.498','display'),control('syncErrorMm','0.001','display')])
layouts = [rotary('HourLayout',750),rotary('MinuteLayout',-450),rotary('DialLayout',45),linear('MasterLayout',10),linear('SlaveLayout',-15),module('ClockGeometry','ClockLayout','kinematicslayout'),module('PairGeometry','MSLayout','kinematicslayout',[control('ratio','-2'),control('offsetMm','5')])]
drivers = [driver(n, l) for n,l in zip(['HourMotor','MinuteMotor','DialMotor','MasterMotor','SlaveMotor'], [m['name'] for m in layouts[:5]])]
state = dict(modules=[module('Control','ControlModule'),module('MotorLayout','MotorLayout',children=layouts),module('MotorDrivers','MotorDrivers',children=drivers),module('Kinematics','Kinematics',children=[layer('Tower','ClockGeometry',['HourMotor','MinuteMotor','DialMotor'],clock),layer('Pair','PairGeometry',['MasterMotor','SlaveMotor'],pair)])])
# The device sends an outline when the motor roots are not subscribed.
def outline(m):
    return {**{k:v for k,v in m.items() if k not in ('controls','children')},'children':[outline(c) for c in m.get('children',[])]}
outline_state=dict(modules=[state['modules'][0],*[outline(m) for m in state['modules'][1:]]])

with sync_playwright() as pw:
    browser = pw.chromium.launch(executable_path=os.environ.get('CHROMIUM') or shutil.which('chromium'), args=['--no-sandbox','--enable-unsafe-swiftshader'])
    page = browser.new_page(viewport={'width':1450,'height':1000})
    errors=[]; page.on('pageerror',lambda e: errors.append(str(e)))
    sources={f.name:f.read_text() for f in ui.glob('*.js')}
    sources['app.js']=sources['app.js'].replace('document.addEventListener("DOMContentLoaded", init);','')+'''\nwindow.previewSmoke={
        start(){selectedModule="Control"; connectWs(); setupPreviews();},
        chooseRoot(name){selectModule(name);},
        patchModel:applyStatePatch,
    };'''
    page.set_content(re.sub(r'<script[^>]*>.*?</script>|<link[^>]*>','',(ui/'index.html').read_text(),flags=re.S))
    page.add_style_tag(content=(ui/'style.css').read_text())
    page.add_script_tag(content=(ui/'vendor/prism.js').read_text())
    page.evaluate(r'''async sources=>{
        const storage = new Map(); Object.defineProperty(window,'localStorage',{configurable:true,value:{getItem:k=>storage.get(k)??null,setItem:(k,v)=>storage.set(k,String(v)),removeItem:k=>storage.delete(k)}});
        window.fetch=async()=>new Response('{}');
        window.sockets=[]; window.requests=[];
        window.WebSocket=class {
            static OPEN=1;static CONNECTING=0;
            constructor(url){this.url=url;this.readyState=0;sockets.push(this);setTimeout(()=>{if(this.readyState===0){this.readyState=1;this.onopen?.();}},0);}
            send(body){requests.push({url:this.url,body:typeof body==='string'?body:'binary'});}
            close(){this.readyState=3;this.onclose?.();}
        };
        window.latestControl=()=>sockets.filter(s=>s.url.endsWith('/ws')&&s.readyState===1).at(-1);
        window.deliver=data=>latestControl().onmessage({data:JSON.stringify(data)});
        window.subscription=()=>requests.filter(r=>r.url.endsWith('/ws')&&r.body.startsWith('{"subscribe"')).map(r=>JSON.parse(r.body)).at(-1);
        const urls = new Map(); const build=name=>{if(urls.has(name))return urls.get(name);const code=sources[name].replace(/(from\s+["'])\.\/([^"']+)(["'])/g,(_,a,n,b)=>a+build(n)+b);const url=URL.createObjectURL(new Blob([code],{type:'text/javascript'}));urls.set(name,url);return url;};
        await import(build('app.js'));previewSmoke.start();
    }''', sources)
    page.wait_for_function('!!latestControl() && !!subscription()')
    page.evaluate('s=>deliver(s)', outline_state)
    toggle=page.locator('#preview-kind'); picker=page.locator('#motor-preview-select'); content=page.locator('#motor-preview-content')
    toggle.wait_for(state='visible'); assert toggle.inner_text()=='Lights'
    assert page.evaluate('sockets.some(s=>s.url.endsWith("/wsp")&&s.readyState===1)')
    assert 'MotorLayout' not in page.evaluate('subscription().subscribe')
    toggle.click(); page.wait_for_function('subscription().subscribe.includes("MotorLayout")')
    request=page.evaluate('subscription()'); assert len(request['subscribe'])+len(request['only'])<=8
    assert set(['Control','MotorLayout','MotorDrivers','Kinematics']).issubset(request['subscribe']) and 'PreviewDriver' not in request['only']
    assert page.evaluate('!sockets.some(s=>s.url.endsWith("/wsp")&&s.readyState<2)')
    assert page.locator('#preview').is_hidden(); assert page.locator('#preview-record').is_hidden()
    print('PASS: shared pane switch, existing eight-slot subscription limit, light stream stopped')
    page.evaluate('s=>deliver(s)',state)
    page.wait_for_function('document.querySelector("#motor-preview-select").value==="Tower"')
    def transform(name): return content.locator(f'[data-axis="{name}"]').get_attribute('transform')
    assert transform('Hour')=='rotate(30 140 140)' and transform('Minute')=='rotate(270 140 140)' and transform('Dial')=='rotate(45 140 140)'
    assert '12:34:56' in content.inner_text() and 'Gravity' in content.inner_text()
    assert '750.000 °' in content.inner_text() and '-450.000 °' in content.inner_text()
    if os.environ.get('MOTOR_PREVIEW_SHOTS'):
        page.locator('.preview-pane').screenshot(path=str(pathlib.Path(os.environ['MOTOR_PREVIEW_SHOTS']) / 'watchtower_preview.png'))
    print('PASS: independently rotated dial and hands, signed multi-turn positions, clock and active program')
    page.evaluate('()=>{window.originalPicker=document.querySelector("#motor-preview-select"); window.originalPanel=document.querySelector("#main").firstElementChild;}')
    page.evaluate('()=>deliver({patch:[{path:"HourLayout/position",value:"-721"},{path:"DialLayout/position",value:"810"},{path:"Clock/clock",value:"12:34:57"}]})')
    page.wait_for_function('document.querySelector(\'[data-axis="Hour"]\')?.getAttribute("transform")==="rotate(359 140 140)"')
    assert transform('Dial')=='rotate(90 140 140)' and '12:34:57' in content.inner_text()
    assert page.evaluate('originalPicker===document.querySelector("#motor-preview-select") && originalPanel===document.querySelector("#main").firstElementChild')
    print('PASS: live WebSocket patch updates without replacing picker or control panel')
    page.evaluate('()=>deliver({patch:[{path:"HourLayout/positionStatus",value:"Restored"},{path:"MinuteLayout/positionStatus",value:"Unknown"},{path:"MinuteLayout/position",value:"--"}]})')
    page.wait_for_function('!document.querySelector(\'[data-axis="Hour"]\') && !document.querySelector(\'[data-axis="Minute"]\')')
    assert 'Restored' in content.inner_text() and 'not confirmed' in content.inner_text()
    print('PASS: unknown and restored axes do not draw confirmed position markers')
    picker.select_option('Pair'); page.wait_for_function('document.querySelector("#motor-preview-content").textContent.includes("Common master range")')
    assert 'Ratio -2' in content.inner_text() and '0.001 mm' in content.inner_text() and '-15.000 mm' in content.inner_text()
    if os.environ.get('MOTOR_PREVIEW_SHOTS'):
        page.locator('.preview-pane').screenshot(path=str(pathlib.Path(os.environ['MOTOR_PREVIEW_SHOTS']) / 'masterslave_preview.png'))
    master=content.locator('[data-axis="Master"]'); before=master.get_attribute('x')
    page.evaluate('()=>deliver({patch:[{path:"MasterLayout/position",value:"45"},{path:"SlaveLayout/position",value:"-55"},{path:"MasterLayout/maxEndSwitch",value:"Active"}]})')
    page.wait_for_function('document.querySelector("#motor-preview-content").textContent.includes("Outside physical travel")')
    assert master.get_attribute('x')!=before and 'Outside soft limits' in content.inner_text()
    assert content.locator('.motor-switch[data-state="Active"]').inner_text()=='MAX: Active'
    print('PASS: MasterSlave rails, common travel, ratio/offset, position changes, soft/physical limits and switches')
    picker.select_option(''); page.wait_for_function('document.querySelectorAll("#motor-preview-content .motor-axis").length===5')
    assert 'HourMotor' in content.inner_text()
    print('PASS: independent rotary and linear motor overview')
    page.locator('#preview-close').click(); page.wait_for_function('!subscription().subscribe.includes("MotorLayout")')
    assert page.locator('.workspace').evaluate('(e)=>e.classList.contains("preview-hidden")')
    page.evaluate('s=>deliver(s)',outline_state)
    page.locator('#preview-show').click(); page.wait_for_function('subscription().subscribe.includes("MotorLayout")')
    page.wait_for_function('document.querySelector("#motor-preview-content").textContent.includes("Waiting")')
    page.evaluate('s=>deliver(s)',state); page.wait_for_function('document.querySelectorAll("#motor-preview-content .motor-axis").length===5')
    print('PASS: hide releases added subscriptions; re-show waits for full motor state')
    page.evaluate('()=>latestControl().close()')
    page.wait_for_function('!document.querySelector("#motor-preview-content [data-axis]")')
    page.wait_for_function('!!latestControl()')
    page.evaluate('s=>deliver(s)',state); page.wait_for_function('document.querySelectorAll("#motor-preview-content .motor-axis").length===5')
    print('PASS: disconnect clears position markers and reconnect restores only fresh state')
    page.set_viewport_size({'width':450,'height':750})
    page.wait_for_function('document.querySelector(".workspace").classList.contains("mode-pip")')
    assert page.locator('#preview-close').is_visible() and toggle.is_visible()
    assert page.locator('.preview-pane').evaluate('(e)=>e.scrollWidth<=e.clientWidth+2')
    print('PASS: motor pane fits narrow floating layout')
    toggle.click(); page.wait_for_function('subscription().only.includes("PreviewDriver")')
    page.wait_for_function('sockets.some(s=>s.url.endsWith("/wsp")&&s.readyState===1)')
    assert page.locator('#motor-preview').is_hidden() and page.locator('#preview-record').is_visible()
    print('PASS: return to lights restores light stream and normal preview controls')
    page.evaluate('()=>deliver({modules:[{name:"Control",type:"ControlModule",role:"generic",enabled:true,controls:[],children:[]}]})')
    toggle.wait_for(state='hidden')
    print('PASS: non-motor firmware does not show the preview toggle')
    assert not errors, errors
    print('Page errors:',errors)
    browser.close()
