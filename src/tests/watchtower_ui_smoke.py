# Offline UI smoke test. Requires Python Playwright and Chromium.
# Run from any directory; no device, server or network is needed.
import tempfile, shutil, pathlib, os, re
from playwright.sync_api import sync_playwright
src=pathlib.Path(__file__).resolve().parents[1] / 'ui'
with tempfile.TemporaryDirectory() as tmp:
    ui=pathlib.Path(tmp); shutil.copytree(src,ui,dirs_exist_ok=True)
    code=(ui/'app.js').read_text(); code=code.replace('document.addEventListener("DOMContentLoaded", init);','')
    code+='''\nwindow.uiSmoke = {
        mount(mod) { state = {modules: [mod]}; selectedModule = mod.name; document.getElementById("main").replaceChildren(createCard(mod, 1).card); },
        patch(mod) { state.modules = [mod]; updateModuleControls(mod); },
        rerender() { document.getElementById("main").replaceChildren(createCard(state.modules[0], 1).card); },
        rename(from, to) { renameViewKeys(from, to); },
        accepts(yes) { availableTypes = yes ? [{name:"Watchtower", acceptsChildRoles:"motorprogram"}] : []; },
        matches(mod) { const layout = controlSections(mod); return controlSectionsMatch(document.querySelector(".card"), layout); },
        targets(kind) { return assignableTargets(kind); },
        mountTree(root) {
            availableTypes = [
                {name:"Kinematics", acceptsChildRoles:"kinematicslayer"}, {name:"KinLayer", acceptsChildRoles:"kinematics"},
                {name:"Watchtower", acceptsChildRoles:"motorprogram"}, {name:"MasterSlave", acceptsChildRoles:"motorprogram"}, {name:"CrazyProgram", role:"motorprogram"}, {name:"GravityProgram", role:"motorprogram"}, {name:"ScriptProgram", role:"motorprogram"},
            ];
            state = {modules: [root]}; selectedModule = root.name; selectedTabs = {}; renderCards();
        },
    };\n'''
    (ui/'app.js').write_text(code)
    shutil.copyfile(ui/'vendor/prism.js',ui/'prism.js')
    controls=[]
    def ctrl(name,type,value=None,**meta): controls.append(dict(name=name,type=type,value=value,**meta))
    # The current Watchtower control schema, including the actual slider/number split.
    for name,value,minimum,maximum in [('hours',12,0,23),('minutes',0,0,59),('crazySpeedPercent',80,10,100),('returnSpeedPercent',50,10,100),('gravityDamping',72,10,90)]:
        ctrl(name,'uint8',value,min=minimum,max=maximum)
    for name,value,minimum,maximum in [('crazyMinDegrees',90,1,3600),('crazyMaxDegrees',1080,1,3600),('crazyPauseMs',200,0,5000),('crazyDurationSec',0,0,3600),('gravityCenterDeg',180,0,359),('gravityHourMs',1800,250,10000),('gravityMinuteMs',2400,250,10000)]:
        ctrl(name,'uint16',value,min=minimum,max=maximum,numberField=True)
    for name in ['syncTime','gravity','normal','crazy','stop','abort']: ctrl(name,'button',0)
    for name,value in [('clock','12:00:00'),('status','Normal'),('gravityHourSwing','--'),('gravityMinuteSwing','--')]: ctrl(name,'display',value)
    ctrl('gravityScript','filepath','Gravity.mls',dir='/moonlive',ext='.mls')
    mod=dict(name='Clock',type='Watchtower',role='kinematics',enabled=True,controls=controls,children=[])
    script='class Gravity { int nextAngle() { return dampedAngle; } }'
    errors=[]
    with sync_playwright() as pw:
        browser=pw.chromium.launch(executable_path=os.environ.get('CHROMIUM') or shutil.which('chromium'),args=['--no-sandbox'])
        page=browser.new_page(viewport={'width':1200,'height':1000})
        page.on('pageerror',lambda e: errors.append(str(e)))
        sources={f.name:f.read_text() for f in ui.glob('*.js') if f.name!='prism.js'}
        def load(snapshot={}):
            html=re.sub(r'<script[^>]*>.*?</script>|<link[^>]*>', '', (ui/'index.html').read_text(),flags=re.S)
            page.set_content(html)
            page.add_style_tag(content=(ui/'style.css').read_text())
            page.add_script_tag(content=(ui/'prism.js').read_text())
            page.evaluate(r"""async ({sources,snapshot,script})=>{
                const storage = new Map(Object.entries(snapshot));
                Object.defineProperty(window,'localStorage',{configurable:true,value:{getItem:k=>storage.get(k)??null,setItem:(k,v)=>storage.set(k,String(v)),removeItem:k=>storage.delete(k)}});
                window.storageSnapshot=()=>Object.fromEntries(storage);
                window.apiWrites=[];
                window.fetch=async (path,opts={})=>{
                    const u=String(path);
                    if (opts.method==='POST') { apiWrites.push({path:u,body:opts.body}); if(u.startsWith('/api/file?')) return new Response('test failure',{status:500}); }
                    if(u.startsWith('/api/file?')) return new Response(script);
                    if(u.startsWith('/api/dir?')) return new Response(JSON.stringify([{name:'Gravity.mls',isDir:false}]));
                    return new Response('{}');
                };
                const urls = new Map();
                const build = name => {
                    if (urls.has(name)) return urls.get(name);
                    const code = sources[name].replace(/(from\s+["'])\.\/([^"']+)(["'])/g,(_,a,n,b)=>a+build(n)+b);
                    const url=URL.createObjectURL(new Blob([code],{type:'text/javascript'})); urls.set(name,url); return url;
                };
                await import(build('app.js'));
            }""",dict(sources=sources,snapshot=snapshot,script=script))
        load()
        page.wait_for_function('!!window.uiSmoke')
        page.evaluate('(m) => uiSmoke.mount(m)',mod)
        group=page.locator('details.control-section')
        assert group.count()==5
        assert page.locator('details.control-section[open]').count()==0
        assert page.locator('.card > .control-row[data-key]').count()==7
        assert page.locator('.card > .control-row[data-key=stop] button').is_visible()
        assert page.locator('.card > .control-row[data-key=abort] button').is_visible()
        assert page.locator('.control-row[data-key=gravityDamping] input[type=range]').count()==1
        assert page.evaluate('(m)=>uiSmoke.matches(m)',mod)
        assert page.locator('.card .control-row[data-key]').count()==len(controls)
        assert page.evaluate('apiWrites.length')==0
        for command in ('stop','abort'):
            page.locator(f'.card > .control-row[data-key={command}] button').click()
            page.wait_for_function('(c)=>apiWrites.some(w=>w.path==="/api/control" && JSON.parse(w.body).control===c)',arg=command)
        print('PASS: five collapsed groups, all controls rendered once, stop and abort dispatch their original API commands')
        gravity=page.locator('details[data-control-section=gravity]')
        gravity.locator('summary').click(); assert gravity.evaluate('(e)=>e.open')
        toggle=page.locator('.fileedit-toggle'); pane=page.locator('.control-fileedit')
        assert pane.is_hidden() and toggle.get_attribute('aria-expanded')=='false'
        toggle.click(); assert pane.is_visible() and toggle.get_attribute('aria-expanded')=='true'
        textarea=page.locator('.fm-editor-body'); page.wait_for_function('(s)=>document.querySelector(".fm-editor-body").value===s',arg=script)
        page.evaluate('window.originalEditor = document.querySelector(".fm-editor-body"); window.originalGroup = document.querySelector("details[data-control-section=gravity]")')
        for c in controls:
            if c['name']=='clock': c['value']='12:00:01'
            if c['name']=='gravityDamping': c['value']=50
        page.evaluate('(m)=>uiSmoke.patch(m)',mod)
        assert page.locator('.card > .control-row[data-key=clock] .display').inner_text()=='12:00:01'
        assert page.locator('.control-row[data-key=gravityDamping] input[type=range]').input_value()=='50'
        assert page.evaluate('originalEditor===document.querySelector(".fm-editor-body") && originalGroup===document.querySelector("details[data-control-section=gravity]")')
        print('PASS: live values update without replacing editor or group DOM')
        textarea.fill(script+'\n// retained edit'); toggle.click(); assert pane.is_hidden()
        toggle.click(); assert textarea.input_value().endswith('// retained edit')
        print('PASS: editor collapse and reopen retain unsaved text, even when save fails')
        textarea.blur(); page.wait_for_timeout(200)
        page.evaluate('uiSmoke.rerender()'); assert gravity.evaluate('(e)=>e.open') and pane.is_visible()
        print('PASS: disclosure state survives card rebuild')
        toggle.click(); gravity.locator('summary').click(); page.wait_for_timeout(100)
        snapshot=page.evaluate('storageSnapshot()'); page.close(); page=browser.new_page(viewport={'width':1200,'height':1000}); page.on('pageerror',lambda e: errors.append(str(e))); load(snapshot); page.wait_for_function('!!window.uiSmoke'); page.evaluate('(m)=>uiSmoke.mount(m)',mod)
        gravity=page.locator('details[data-control-section=gravity]'); toggle=page.locator('.fileedit-toggle'); pane=page.locator('.control-fileedit')
        assert not gravity.evaluate('(e)=>e.open')
        gravity.locator('summary').click(); assert pane.is_hidden()
        print('PASS: saved disclosure state restored in a fresh page')
        toggle.click(); page.wait_for_timeout(100); page.evaluate('uiSmoke.rename("Clock", "Tower")')
        mod['name']='Tower'; page.evaluate('(m)=>uiSmoke.mount(m)',mod)
        assert gravity.evaluate('(e)=>e.open') and pane.is_visible()
        print('PASS: disclosure state follows module rename')
        page.evaluate('uiSmoke.accepts(true)'); page.evaluate('uiSmoke.rerender()'); assert page.locator('.card > .control-row[data-key=stop] button').is_visible()
        print('PASS: parent main controls remain visible if future child roles are accepted')
        # Unknown controls remain accessible, and empty groups are omitted.
        mod['controls'].append(dict(name='futureCommand',type='button',value=0)); page.evaluate('(m)=>uiSmoke.mount(m)',mod)
        assert page.locator('.card > .control-row[data-key=futureCommand] button').is_visible()
        for c in mod['controls']:
            if c['name'] in ('gravityHourSwing','gravityMinuteSwing'): c['hidden']=True
        page.evaluate('document.activeElement.blur()')
        page.evaluate('(m)=>uiSmoke.patch(m)',mod); assert page.locator('details[data-control-section=diagnostics]').count()==0
        page.evaluate('(m)=>uiSmoke.patch(m)',mod); assert page.evaluate('(m)=>uiSmoke.matches(m)',mod)
        print('PASS: unknown controls remain visible; hidden-flag schema changes remove empty groups and converge')
        # Verify unrelated module and generic editor.
        other=dict(name='Effect',type='MoonLiveEffect',role='effect',enabled=True,controls=[dict(name='script',type='filepath',value='Gravity.mls',dir='/moonlive',ext='.mls'),dict(name='status',type='display',value='OK')],children=[])
        page.evaluate('(m)=>uiSmoke.mount(m)',other)
        assert page.locator('details.control-section').count()==0 and pane.is_hidden()
        toggle.click(); assert pane.is_visible()
        print('PASS: ordinary leaf rendering unchanged; editor toggle available generically')
        page.evaluate("document.querySelector('.card').style.width='300px'")
        assert page.locator('.fileedit-bar').evaluate('(e)=>e.scrollWidth<=e.clientWidth+1')
        print('PASS: editor toolbar fits narrow cards')
        # Real nested shape: the Watchtower card is at depth 2 under a tabbed root.
        def pick(names):
            return [dict(c, hidden=False) for c in controls if c['name'] in names]
        start=dict(name='start',type='button',value=0)
        crazy=dict(name='Crazy',type='CrazyProgram',role='motorprogram',enabled=True,controls=[start]+pick(['crazySpeedPercent','crazyMinDegrees','crazyMaxDegrees','crazyPauseMs','crazyDurationSec']),children=[])
        gravity_program=dict(name='Gravity',type='GravityProgram',role='motorprogram',enabled=True,controls=[start]+pick(['gravityScript','gravityDamping','gravityCenterDeg','gravityHourMs','gravityMinuteMs','gravityHourSwing','gravityMinuteSwing']),children=[])
        tower=dict(name='Tower2',type='Watchtower',role='kinematics',enabled=True,controls=pick(['clock','status','normal','stop','abort','hours','minutes','syncTime','returnSpeedPercent'])+[dict(name='activeProgram',type='display',value='--')],children=[crazy,gravity_program])
        layer=dict(name='ClockLayer',type='KinLayer',role='kinematicslayer',enabled=True,controls=[],children=[tower])
        root=dict(name='Kinematics',type='Kinematics',role='generic',enabled=True,controls=[],children=[layer])
        page.evaluate('(m)=>uiSmoke.mountTree(m)',root)
        tower_card=page.locator('.card[data-module=Tower2]')
        assert tower_card.locator(':scope > .control-row[data-key=stop] button').is_visible()
        assert tower_card.locator(':scope > .control-row[data-key=abort] button').is_visible()
        assert page.locator('.card[data-module=Crazy]').is_visible() and page.locator('.card[data-module=Gravity]').count()==0
        assert page.locator('.tab[data-tab-mid=Gravity]').is_visible()
        writes=page.evaluate('apiWrites.length')
        page.locator('.tab[data-tab-mid=Gravity]').click()
        assert page.locator('.card[data-module=Gravity]').is_visible() and page.locator('.card[data-module=Crazy]').count()==0
        assert tower_card.locator(':scope > .control-row[data-key=stop] button').is_visible()
        assert page.locator('.card[data-module=Gravity] .control-fileedit').is_hidden()
        assert page.evaluate('apiWrites.length')==writes
        print('PASS: nested program tabs show only one child, do not start motion, and leave parent stop/abort visible')
        page.locator('.card[data-module=Gravity] .control-row[data-key=start] button').click()
        page.wait_for_function('apiWrites.some(w=>w.path==="/api/control" && JSON.parse(w.body).control==="start" && JSON.parse(w.body).module==="Gravity")')
        page.locator('.card[data-module=Gravity] .fileedit-toggle').click()
        assert page.locator('.card[data-module=Gravity] .control-fileedit').is_visible()
        page.locator('.tab[data-tab-mid=Crazy]').click()
        page.locator('.tab[data-tab-mid=Gravity]').click()
        assert page.locator('.card[data-module=Gravity] .control-fileedit').is_visible()
        print('PASS: explicit start addresses the selected child; script disclosure survives nested tab changes')
        # MasterSlave uses the same program tabs, but the controls use millimetres.
        def field(name, value, minimum, maximum, typ='uint16'):
            return dict(name=name,type=typ,value=value,min=minimum,max=maximum,numberField=True)
        linear_crazy=dict(crazy,name='LinearCrazy',controls=[start]+pick(['crazySpeedPercent','crazyPauseMs','crazyDurationSec'])+[field('crazyMinMm',1,1,10000),field('crazyMaxMm',10,1,10000)])
        linear_gravity=dict(gravity_program,name='LinearGravity',controls=[start]+pick(['gravityScript','gravityDamping'])+[field('gravityCenterMm',0,-5000,5000,'int16'),field('gravityHalfMs',1800,250,10000),dict(name='gravityMasterSwing',type='display',value='--')])
        master_controls=[dict(name='status',type='display',value='Ready'),dict(name='activeProgram',type='display',value='--'),dict(name='commonTravelMm',type='display',value='-22.497 .. 27.497')]
        master_controls += [field('speedMmPerSec',5,1,255),field('distanceMm',10,1,5000),field('targetPositionMm',0,-5000,5000,'int16'),field('resyncSpeedMmPerSec',1,1,255,'int16')]
        master_controls += [dict(name=name,type='button',value=0) for name in ('jogForward','jogReverse','cue','runForward','runReverse','resync','stop','abort')]
        master_controls += [dict(name=name,type='display',value='0.000') for name in ('slaveTargetMm','syncErrorMm')]
        ms=dict(name='PairController',type='MasterSlave',role='kinematics',enabled=True,controls=master_controls,children=[linear_crazy,linear_gravity])
        pair=dict(layer,name='Pair',children=[ms]); root=dict(root,children=[pair])
        page.evaluate('(m)=>uiSmoke.mountTree(m)',root)
        card=page.locator('.card[data-module=PairController]')
        assert card.locator(':scope > .control-row[data-key=commonTravelMm]').is_visible()
        assert card.locator(':scope > .control-row[data-key=stop] button').is_visible()
        assert card.locator(':scope > .control-row[data-key=abort] button').is_visible()
        manual=card.locator(':scope > details[data-control-section=movement]')
        assert not manual.evaluate('(e)=>e.open')
        manual.locator('summary').click(); assert manual.locator('[data-key=cue] button').is_visible()
        writes=page.evaluate('apiWrites.length')
        page.locator('.tab[data-tab-mid=LinearGravity]').click()
        gcard=page.locator('.card[data-module=LinearGravity]')
        gcard.locator('details[data-control-section=gravity] summary').click()
        assert gcard.locator('[data-key=gravityCenterMm] input').is_visible()
        assert gcard.locator('[data-key=gravityCenterDeg]').count()==0
        assert card.locator(':scope > .control-row[data-key=stop] button').is_visible()
        assert gcard.locator('.control-fileedit').is_hidden()
        assert page.evaluate('apiWrites.length')==writes
        gcard.locator('[data-key=start] button').click()
        page.wait_for_function('apiWrites.some(w=>w.path==="/api/control" && JSON.parse(w.body).control==="start" && JSON.parse(w.body).module==="LinearGravity")')
        print('PASS: MasterSlave tabs, common range, collapsed manual controls and linear Gravity start dispatch')
        # ScriptProgram uses existing nested tabs and shared editor disclosure.
        script_controls=[start,dict(name='motionScript',type='filepath',value='Gravity.mls',dir='/moonlive',ext='.mls'),field('scriptMaxMm',10,1,10000),field('scriptPauseMs',200,0,5000),field('scriptDurationSec',20,0,3600),dict(name='scriptMasterMove',type='display',value='--')]
        ms['children'].append(dict(name='LinearScript',type='ScriptProgram',role='motorprogram',enabled=True,controls=script_controls,children=[]))
        page.evaluate('(m)=>uiSmoke.mountTree(m)',root)
        writes=page.evaluate('apiWrites.length')
        page.locator('.tab[data-tab-mid=LinearScript]').click()
        scard=page.locator('.card[data-module=LinearScript]')
        assert scard.locator('.control-fileedit').is_hidden()
        assert scard.locator('details[data-control-section=motion]').count()==1
        assert scard.locator('details[data-control-section=diagnostics]').count()==1
        assert scard.locator('details[open]').count()==0
        scard.locator('details[data-control-section=motion] summary').click()
        assert scard.locator('[data-key=scriptMaxMm] input').is_visible()
        assert card.locator(':scope > .control-row[data-key=stop] button').is_visible()
        assert page.evaluate('apiWrites.length')==writes
        scard.locator('[data-key=start] button').click()
        page.wait_for_function('apiWrites.some(w=>w.path==="/api/control" && JSON.parse(w.body).control==="start" && JSON.parse(w.body).module==="LinearScript")')
        print('PASS: ScriptProgram nested tab, collapsible settings and editor, explicit start')
        # The assignment picker offers only live, unconfirmed visible buttons to switches.
        targets=dict(name='Target',type='Watchtower',role='kinematics',enabled=True,children=[],controls=[
            dict(name='stop',type='button',value=0,live=True),
            dict(name='home',type='button',value=0,live=True,confirm=True),
            dict(name='plain',type='button',value=0),
            dict(name='hidden',type='button',value=0,live=True,hidden=True),
            dict(name='readonly',type='button',value=0,live=True,readonly=True),
            dict(name='speed',type='uint8',value=20,min=1,max=100)])
        targets['children']=[dict(name='Script',type='ScriptProgram',role='motorprogram',enabled=True,controls=[dict(name='start',type='button',value=0,live=True)],children=[])]
        page.evaluate('(m)=>uiSmoke.mount(m)',targets)
        for kind,expected in [('switch',{('Target','stop'),('Target','speed'),('Script','start')}),('encoder',{('Target','speed')}),('fader',{('Target','speed')})]:
            assert {(x['module'],x['control']) for x in page.evaluate('(k)=>uiSmoke.targets(k)',kind)}==expected
        print('PASS: live button assignment is switch-only; confirmed, hidden, readonly and ordinary buttons excluded')
        print('Page errors:',errors)
        assert not errors,errors
        browser.close()
