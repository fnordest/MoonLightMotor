// Read-only physical-axis preview. Positions are pulse-derived layout coordinates,
// never commanded targets or a browser-side prediction of the motor trajectory.
const roots = ["MotorLayout", "MotorDrivers", "Kinematics"];
const modeKey = "mm_preview_kind";
const selectionKey = "mm_motor_preview_selection";
const read = (key, fallback) => { try { return localStorage.getItem(key) ?? fallback; } catch { return fallback; } };
const save = (key, value) => { try { localStorage.setItem(key, value); } catch { /* view preference only */ } };
const val = (mod, name) => mod?.controls?.find(c => c.name === name)?.value;
const num = v => (typeof v === "number" || (typeof v === "string" && v.trim() !== "")) && Number.isFinite(Number(v)) ? Number(v) : null;
const angle = v => ((v % 360) + 360) % 360;
const fmt = v => v === null ? "—" : v.toFixed(3);
const on = m => m.enabled !== false && !m.held;
const clamp = (v, min, max) => Math.min(max, Math.max(min, v));

export function motorPreviewSubscription(root, withChildren, only, motors) {
    // The device has eight subscription slots. In motor mode the light PreviewDriver
    // is not needed: dropping it leaves room for all three motor roots even on Control.
    return { subscribe: [...new Set([...(root ? [root] : []), ...withChildren, ...(motors ? roots : [])])],
             only: motors ? only.filter(n => n !== "PreviewDriver") : only };
}

export function motorPreviewModel(state) {
    const modules = new Map(), enabled = new Map();
    const walk = (list, parentOn = true) => { for (const m of list || []) {
        modules.set(m.name, m); enabled.set(m.name, parentOn && on(m)); walk(m.children, parentOn && on(m));
    } };
    walk(state?.modules);
    const root = type => state?.modules?.find(m => m.type === type);
    const available = roots.every(type => !!root(type));
    const complete = available && roots.every(type => Array.isArray(root(type).controls));
    const axis = (driverName, label) => {
        const d = modules.get(driverName);
        const l = modules.get(val(d, "layout"));
        const physical = l?.type === "RotaryLayout" || l?.type === "LinearMotorLayout";
        const rotary = l?.type === "RotaryLayout";
        const ref = physical ? val(l, "positionStatus") || "Unknown" : "No layout";
        const p = physical ? num(val(l, "position")) : null;
        const usable = physical && ref === "Referenced" && p !== null && enabled.get(d?.name) && enabled.get(l?.name);
        const continuous = rotary && (val(l, "continuousRotation") === true || val(l, "continuousRotation") === 1);
        const soft = num(val(l, "softLimitMm"));
        const travel = num(val(l, "travelDistanceMm"));
        const min = rotary ? num(val(l, "minAngleDeg")) : soft === null ? null : -soft;
        const max = rotary ? num(val(l, "maxAngleDeg")) : soft;
        return { label: label || driverName || "Unassigned", driver: driverName || "Unassigned", layout: physical ? l.name : "—",
                 rotary, physical, continuous, position: p, usable: !!usable, reference: ref,
                 enabled: !!(enabled.get(d?.name) && enabled.get(l?.name)), state: val(d, "state") || "Unavailable",
                 min, max, travel, switches: [["MIN", val(l, "minEndSwitch")], ["MAX", val(l, "maxEndSwitch")], ["INDEX", val(l, "indexSwitch")]].filter(s => s[1] && s[1] !== "Not configured") };
    };
    const axes = (root("MotorDrivers")?.children || []).filter(m => m.role === "motordriver").map(m => axis(m.name));
    const views = [];
    for (const layer of root("Kinematics")?.children || []) {
        if (layer.role !== "kinematicslayer") continue;
        const layout = modules.get(val(layer, "layoutName"));
        const kind = layout?.type === "ClockLayout" ? "clock" : layout?.type === "MSLayout" ? "pair" : null;
        if (!kind) continue;
        const names = kind === "clock" ? ["Hour", "Minute", "Dial"] : ["Master", "Slave"];
        const keys = ["masterDriverName", "slaveDriverName", "thirdDriverName"];
        const controller = (layer.children || []).find(m => m.type === (kind === "clock" ? "Watchtower" : "MasterSlave") && enabled.get(m.name));
        views.push({ id: layer.name, label: `${layer.name} · ${kind === "clock" ? "Watchtower" : "MasterSlave"}`,
                     kind, axes: names.map((name, i) => axis(val(layer, keys[i]), name)), enabled: enabled.get(layer.name),
                     status: val(controller, "status") || val(layer, "status") || "Unavailable", active: val(controller, "activeProgram") || "",
                     clock: val(controller, "clock") || "", range: val(controller, "commonTravelMm") || "",
                     error: val(controller, "syncErrorMm") || "", ratio: val(layout, "ratio"), offset: val(layout, "offsetMm") });
    }
    return { available, complete, axes, views };
}

function el(tag, cls, text) {
    const e = document.createElement(tag); if (cls) e.className = cls;
    if (text !== undefined) e.textContent = text; return e;
}
function svg(tag, attrs, parent, text) {
    const e = document.createElementNS("http://www.w3.org/2000/svg", tag);
    for (const [k,v] of Object.entries(attrs)) e.setAttribute(k, String(v));
    if (text !== undefined) e.textContent = text;
    if (parent) parent.append(e); return e;
}
const colors = ["var(--yellow)", "var(--teal)", "var(--blue)"];
function graphic(w,h,label) { return svg("svg", {viewBox:`0 0 ${w} ${h}`, role:"img", "aria-label":label}); }
function circle(g,x,y,r,attrs={}) { return svg("circle", {cx:x,cy:y,r,...attrs},g); }
function line(g,x1,y1,x2,y2,attrs={}) { return svg("line", {x1,y1,x2,y2,...attrs},g); }
function text(g,x,y,label,attrs={}) { return svg("text", {x,y,"text-anchor":"middle",fill:"currentColor","font-size":11,...attrs},g,label); }
function clockFace(view) {
    const g = graphic(280, 280, "Watchtower physical orientations"), cx=140, cy=140;
    const [hour, minute, dial] = view.axes;
    circle(g,cx,cy,122,{fill:"none",stroke:"var(--border)","stroke-width":2});
    // This fixed mark belongs to the tower, not the rotating dial.
    svg("path",{d:"M140 5 L134 14 H146 Z",fill:"var(--fg-muted)"},g);
    if (dial.usable && dial.rotary) {
        const face=svg("g",{transform:`rotate(${angle(dial.position)} ${cx} ${cy})`, "data-axis":"Dial"},g);
        circle(face,cx,cy,111,{fill:"none",stroke:colors[2],"stroke-opacity":.7});
        for (let i=0;i<60;i++) line(face,cx,cy-109,cx,cy-(i%5===0?99:105),{transform:`rotate(${i*6} ${cx} ${cy})`,stroke:"currentColor","stroke-opacity":i%5===0?.85:.3});
        for (let i=1;i<=12;i++) {
            const a=i*Math.PI/6;
            text(face,cx+85*Math.sin(a),cy-85*Math.cos(a)+4,String(i),{"font-size":14});
        }
    } else text(g,cx,cy-85,"Dial not referenced",{fill:"var(--fg-muted)"});
    for (const [i,a] of [hour,minute].entries()) if (a.usable && a.rotary) {
        line(g,cx,cy+10,cx,cy-(i===0?57:96),{transform:`rotate(${angle(a.position)} ${cx} ${cy})`,stroke:colors[i],"stroke-width":i===0?8:4,"stroke-linecap":"round","data-axis":a.label});
    }
    circle(g,cx,cy,5,{fill:"currentColor"});
    return g;
}
function rotaryFace(a,color) {
    const g=graphic(260,145,`${a.label} rotary position`), cx=130,cy=69;
    circle(g,cx,cy,54,{fill:"none",stroke:"var(--border)","stroke-width":2});
    for(let i=0;i<12;i++) line(g,cx,cy-54,cx,cy-48,{transform:`rotate(${i*30} ${cx} ${cy})`,stroke:"var(--fg-muted)"});
    text(g,cx,9,"0°",{"font-size":9});
    if(a.usable) line(g,cx,cy,cx,cy-44,{transform:`rotate(${angle(a.position)} ${cx} ${cy})`,stroke:color,"stroke-width":4,"stroke-linecap":"round","data-axis":a.label});
    circle(g,cx,cy,3,{fill:"currentColor"});
    text(g,cx,141,a.usable?`${angle(a.position).toFixed(1)}°` : "No confirmed position",{fill:"var(--fg-muted)"});
    return g;
}
function linearRail(a,color) {
    const g=graphic(280,76,`${a.label} linear travel`);
    if (!(a.travel>0 && a.min!==null && a.max!==null && a.min<a.max)) {
        text(g,140,38,"Travel geometry unavailable",{fill:"var(--fg-muted)"}); return g;
    }
    const half=a.travel/2, x=p=>16+(clamp(p,-half,half)+half)/(2*half)*248;
    svg("rect",{x:16,y:29,width:248,height:10,rx:4,fill:"var(--border)"},g);
    svg("rect",{x:x(a.min),y:29,width:x(a.max)-x(a.min),height:10,rx:3,fill:color,"fill-opacity":.35},g);
    for(const p of [-half,half]) line(g,x(p),20,x(p),48,{stroke:"var(--fg-muted)"});
    for(const p of [a.min,a.max]) line(g,x(p),23,x(p),45,{stroke:color,"stroke-dasharray":"3 2"});
    text(g,16,63,`${-half}`,{"text-anchor":"start"}); text(g,264,63,`${half}`,{"text-anchor":"end"});
    text(g,140,63,"mm",{fill:"var(--fg-muted)"});
    if(a.usable) {
        svg("rect",{x:x(a.position)-5,y:19,width:10,height:30,rx:3,fill:color,"data-axis":a.label},g);
        if(a.position < -half || a.position > half) text(g,140,12,"Outside physical travel",{fill:"var(--red)"});
        else if(a.position < a.min || a.position > a.max) text(g,140,12,"Outside soft limits",{fill:"var(--yellow)"});
    } else text(g,140,12,"No confirmed position",{fill:"var(--fg-muted)"});
    return g;
}
function axisCard(a,i,draw=true) {
    const color=colors[i%colors.length], card=el("section","motor-axis");
    const heading=el("div","motor-axis-heading"); heading.append(el("strong","",a.label),el("span","motor-axis-ref",a.enabled?a.reference:"Disabled / unavailable"));
    card.append(heading);
    if(a.label!==a.driver) card.append(el("div","motor-preview-muted",a.driver));
    if(!a.physical) { card.append(el("p","motor-preview-muted","Assign a physical motor layout.")); return card; }
    const value=el("div","motor-axis-value",`${fmt(a.position)} ${a.rotary?"°":"mm"}`); value.style.color=color;
    card.append(value,el("div","motor-preview-muted",`${a.layout} · ${a.state}${a.reference!=="Referenced"?" · not confirmed":""}`));
    if(draw) card.append(a.rotary?rotaryFace(a,color):linearRail(a,color));
    if(a.rotary) card.append(el("div","motor-preview-muted",a.continuous?"Continuous rotation":`Soft limits ${a.min ?? "—"} … ${a.max ?? "—"}°`));
    else card.append(el("div","motor-preview-muted",`Soft limits ${a.min ?? "—"} … ${a.max ?? "—"} mm`));
    if(a.switches.length) {
        const switches=el("div","motor-switches");
        for(const [name,state] of a.switches) { const e=el("span","motor-switch",`${name}: ${state}`); e.dataset.state=state; switches.append(e); }
        card.append(switches);
    }
    return card;
}
function renderView(host, model, selected) {
    const view=model.views.find(v=>v.id===selected);
    if(!view) {
        if(!model.axes.length) host.append(el("p","motor-preview-muted","No motor drivers configured."));
        const grid=el("div","motor-axis-grid"); model.axes.forEach((a,i)=>grid.append(axisCard(a,i))); host.append(grid); return;
    }
    const header=el("div","motor-view-heading");
    header.append(el("strong","",view.label),el("div","motor-preview-muted",`${view.enabled?view.status:"Layer disabled"}${view.active && view.active!=="--"?` · ${view.active}`:""}`));
    if(view.kind==="clock" && view.clock) header.append(el("div","motor-clock-time",view.clock));
    if(view.kind==="pair") {
        header.append(el("div","motor-preview-muted",`Common master range: ${view.range || "—"} mm`),
                      el("div","motor-preview-muted",`Ratio ${view.ratio ?? "—"} · offset ${view.offset ?? "—"} mm · sync error ${view.error || "—"} mm`));
    }
    host.append(header);
    if(view.kind==="clock") host.append(clockFace(view));
    const grid=el("div",view.kind==="clock"?"motor-axis-grid motor-clock-axes":"motor-axis-grid");
    view.axes.forEach((a,i)=>grid.append(axisCard(a,i,view.kind!=="clock"))); host.append(grid);
}

let kind="lights", visible=false, connected=false, snapshot=false, current=null;
let selected="", change=null, pending=false, signature="", optionsSignature="";
function syncKind() {
    const pane=document.querySelector(".preview-pane"), toggle=document.getElementById("preview-kind");
    pane?.classList.toggle("motor-mode",kind==="motors");
    if(toggle) { toggle.textContent=kind==="motors"?"Motors":"Lights"; toggle.setAttribute("aria-pressed",String(kind==="motors")); }
    const host=document.getElementById("motor-preview"); if(host) host.hidden=kind!=="motors";
}
function schedule() {
    if(pending || !visible || kind!=="motors") return;
    pending=true; requestAnimationFrame(()=>{pending=false; paint();});
}
function paint() {
    if(!visible || kind!=="motors") return;
    const body=document.getElementById("motor-preview-content"), picker=document.getElementById("motor-preview-select");
    if(!body || !picker) return;
    const model=connected && snapshot ? motorPreviewModel(current) : null;
    const message=!connected?"Disconnected — positions unavailable":!snapshot||!model?.complete?"Waiting for motor state…":"";
    const options=model?.complete?[{id:"",label:"All motor axes"},...model.views]:[];
    const nextOptions=JSON.stringify(options.map(v=>[v.id,v.label]));
    if(nextOptions!==optionsSignature) {
        picker.replaceChildren(...options.map(v=>{const o=el("option","",v.label);o.value=v.id;return o;}));
        optionsSignature=nextOptions;
    }
    picker.disabled=!!message;
    if(!message) {
        // First visit defaults to the first kinematic view; an explicit All axes choice persists.
        if(selected===null) selected=model.views[0]?.id || "";
        if(!options.some(o=>o.id===selected)) selected="";
        if(picker.value!==selected) picker.value=selected;
    }
    const displayed=model?.views.find(v=>v.id===selected) || model?.axes;
    const next=JSON.stringify(message?[message]:[selected,displayed]);
    if(next===signature) return;
    signature=next; body.replaceChildren();
    if(message) body.append(el("p","motor-preview-muted",message)); else renderView(body,model,selected);
}
function setKind(next) {
    if(kind===next) return;
    kind=next; snapshot=false; signature=""; save(modeKey,kind); syncKind(); change?.(); schedule();
}
export const motorPreview = {
    init(onChange) {
        change=onChange; kind=read(modeKey,"lights")==="motors"?"motors":"lights"; selected=read(selectionKey,null);
        const toggle=document.getElementById("preview-kind"), picker=document.getElementById("motor-preview-select");
        toggle?.addEventListener("click",()=>setKind(kind==="motors"?"lights":"motors"));
        picker?.addEventListener("change",()=>{selected=picker.value;save(selectionKey,selected);schedule();});
        syncKind();
    },
    isMotorMode() { return kind==="motors"; },
    wantsState() { return visible && kind==="motors"; },
    setPaneVisible(value) { if(visible!==value) { visible=value; snapshot=false; schedule(); } },
    connection(value) { connected=value; snapshot=false; schedule(); },
    fullState(state) {
        current=state; snapshot=true;
        const available=roots.every(type=>state?.modules?.some(m=>m.type===type));
        const toggle=document.getElementById("preview-kind"); if(toggle) toggle.hidden=!available;
        if(!available && kind==="motors") setKind("lights");
        schedule();
    },
    update(state) { current=state; schedule(); },
    rename(from,to) { if(selected===from) {selected=to;save(selectionKey,selected);schedule();} }
};
