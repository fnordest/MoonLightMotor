// Native test of the actual framework and motor logic; the platform and motor backend are simulated.
#include "motor/MotorModuleTypes.h"
#include "core/module/StateDocument.h"
#include "core/util/JsonSink.h"
#include "core/services/Services.h"
#include "core/system/ControlModule.h"
#include "platform/platform_net.h"
#include <cassert>
#include <cstdlib>
#include <cstdio>
#include <algorithm>
#include <cmath>
#include <sys/mman.h>
#include <string>

namespace {
uint64_t nowUs = 1000000;
std::string scriptText, motionScriptText;
bool executableMemory = true;
unsigned allocations = 0, dirtyCalls = 0, moves = 0, posMoves = 0, negMoves = 0;
uint32_t lastDirLevel = 0;
int32_t lastCommandSteps = 0;
unsigned pendulumMoves = 0;
struct SimMotor { bool inverted = false; int64_t left = 0; bool active = false; bool continuous = false; int dir = 1; uint32_t speed = 0; };
class SimBackend final : public mm::MotorBackend {
public:
    bool init(const mm::MotorConfig& config, void*& h) override { h = new SimMotor; static_cast<SimMotor*>(h)->inverted = config.invertDirection; ++allocations; return true; }
    bool move(void* h, int32_t steps, uint32_t speed) override {
        auto& m = *static_cast<SimMotor*>(h); if (m.active) return false;
        m.left = steps; m.dir = steps < 0 ? -1 : 1; m.speed = speed; m.active = true; m.continuous = false;
        lastCommandSteps = steps; lastDirLevel = mm::motorDirectionLevel(m.dir, m.inverted);
        ++moves; if (steps > 0) ++posMoves; else ++negMoves; return true;
    }
    bool moveProfile(void* h, int32_t n, uint32_t s, const mm::MotionProfile& profile) override {
        if (!move(h,n,s)) return false;
        if (profile.pendulum) ++pendulumMoves;
        return true;
    }
    bool run(void* h, int8_t d, uint32_t speed) override {
        auto& m = *static_cast<SimMotor*>(h); if (m.active) return false;
        m.dir = d; m.speed = speed; m.active = m.continuous = true; return true;
    }
    bool stop(void* h) override { auto& m = *static_cast<SimMotor*>(h); m.continuous = false; m.left = 0; return true; }
    bool abort(void* h) override { auto& m = *static_cast<SimMotor*>(h); const bool inverted = m.inverted; m = {}; m.inverted = inverted; return true; }
    bool poll(void* h, int32_t& steps, bool& busy) override {
        auto& m = *static_cast<SimMotor*>(h); steps = 0;
        if (m.active) {
            // Accelerated simulation, intentionally NOT a physical timing/acceleration model.
            const int64_t chunk = std::max<int64_t>(1, m.speed / 5);
            if (m.continuous) steps = static_cast<int32_t>(chunk * m.dir);
            else { steps = static_cast<int32_t>(std::clamp(m.left, -chunk, chunk)); m.left -= steps; if (!m.left) m.active = false; }
        }
        busy = m.active; return true;
    }
    void deinit(void* h) override { delete static_cast<SimMotor*>(h); --allocations; }
    bool setSpeed(void* h, uint32_t s) override { static_cast<SimMotor*>(h)->speed = s; return true; }
};
}
namespace mm::platform {
void* alloc(size_t bytes) { return std::malloc(bytes); }
void free(void* p) { std::free(p); }
void* allocInternal(size_t bytes) { return alloc(bytes); }
bool ptrIsPsram(const void*) { return false; }
uintptr_t currentThreadId() noexcept { return 1; }
void* allocExec(size_t bytes) {
    if (!executableMemory) return nullptr;
    void* p = mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    return p == MAP_FAILED ? nullptr : p;
}
void freeExec(void* p, size_t bytes) { if (p) assert(munmap(p, bytes) == 0); }
void writeExec(void* p, const void* src, size_t len) {
    std::memcpy(p, src, len);
    assert(mprotect(p, len, PROT_READ | PROT_EXEC) == 0);
}
bool fsMkdir(const char*) { return true; }
void fsList(const char*, FsListCb, void*) {}
int64_t fsSize(const char* path) {
    if (!std::strcmp(path, "/moonlive/Gravity.mls")) return static_cast<int64_t>(scriptText.size());
    if (!std::strcmp(path, "/moonlive/Sweep.mls")) return static_cast<int64_t>(motionScriptText.size());
    return -1;
}
int fsRead(const char* path, char* buf, size_t maxLen) {
    if (fsSize(path) < 0 || !maxLen) return -1;
    const auto& source = !std::strcmp(path, "/moonlive/Sweep.mls") ? motionScriptText : scriptText;
    const size_t n = std::min(maxLen - 1, source.size());
    std::memcpy(buf, source.data(), n); buf[n] = '\0'; return static_cast<int>(n);
}
bool fsWriteAtomic(const char*, const char*, size_t) { return false; }
bool fsRemove(const char*) { return false; }
uint32_t millis() noexcept { return static_cast<uint32_t>(nowUs / 1000); }
uint32_t micros() noexcept { return static_cast<uint32_t>(nowUs); }
uint64_t uptimeUs() noexcept { return nowUs; }
const BootRecord& bootRecord() { static BootRecord r{}; return r; }
bool TcpConnection::write(const uint8_t*, size_t) { std::abort(); }
}
namespace mm {
MotorBackend* motorBackend(MotorBackendType type) { static SimBackend rmt, mcpwm; return type == MotorBackendType::Rmt ? &rmt : &mcpwm; }
static bool switchConfigured[64]{}, switchLevel[64]{};
bool motorSwitchInit(int8_t pin, bool up, bool down) {
    if (pin < 0 || pin >= 64 || switchConfigured[pin]) return false;
    switchConfigured[pin] = true; switchLevel[pin] = up && !down; return true;
}
void motorSwitchRelease(int8_t pin) { assert(switchConfigured[pin]); switchConfigured[pin] = false; }
bool motorSwitchRead(int8_t pin, bool& high) { if (!switchConfigured[pin]) return false; high = switchLevel[pin]; return true; }
uint32_t motorRandom() { static uint32_t x = 0x12345678; x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; }
}
using namespace mm;
using R = Scheduler::SetControlResult;
static void pass(const char* label) { std::printf("PASS: %s\n",label); }
static void step(Scheduler& s, unsigned n = 1) { for (unsigned i=0;i<n;++i) { nowUs += 20000; s.tick(); } }
static MoonModule* make(const char* type, const char* name) { auto* m=ModuleFactory::create(type); assert(m); m->setName(name); return m; }
static void ok(Scheduler& s,const char* m,const char* c,const char* v) { auto r=s.setControl(m,c,v); if(r!=R::Ok) std::printf("control %s.%s refused: %d\n",m,c,int(r)); assert(r==R::Ok); }
static void doc(Scheduler& s,const char* text,StateSource source=StateSource::Request) { auto r=applyStateDocument(s,text,source); if(!r.ok||r.skipped) std::printf("document error %s at %s, skipped=%d\n",r.error,r.where,r.skipped); assert(r.ok&&!r.skipped); }
static const char* text(MoonModule* m, const char* name) { for (uint8_t i=0;i<m->controls().count();++i) if(!std::strcmp(m->controls()[i].name,name)) return static_cast<const char*>(m->controls()[i].ptr); return ""; }
static void waitIdle(Scheduler& s,MotorService* service) { for (unsigned i=0;i<20000 && service->anyMotionActive();++i) step(s); assert(!service->anyMotionActive()); }
int main() {
    registerMotorModuleTypes(); ModuleFactory::registerType<Services>("Services");
    ModuleFactory::registerType<ControlModule>("ControlModule");
    Scheduler s;
    auto* services=make("Services","Services"); auto* service=static_cast<MotorService*>(make("MotorService","MotorService"));
    assert(services->addChild(service)); service->markWiredByCode(); assert(s.addModule(services));
    for (const char* n:{"MotorLayout","MotorDrivers","MotorEffects","Kinematics"}) assert(s.addModule(make(n,n)));
    auto* control = static_cast<ControlModule*>(make("ControlModule", "Control"));
    assert(s.addModule(control));
    s.setup(); MoonModule::setDirtyHook([]() noexcept {++dirtyCalls;});
    doc(s,R"({"Services":{"ExtraMotor":{"type":"MotorService"}}})"); step(s,2); assert(MotorService::instance()==service);
    doc(s,R"({"Services":{"ExtraMotor":null}})"); step(s,2); assert(MotorService::instance()==service);
    pass("non-wired service cannot replace the boot singleton");
    // All motor command descriptors are live, and the HTTP metadata opts in only live buttons.
    unsigned buttonCount = 0, confirmedCount = 0;
    for (const char* type : {"MotorDriver", "McpwmMotorDriver", "JogEffect", "RunEffect", "KinLayer", "MasterSlave",
                             "Watchtower", "CrazyProgram", "GravityProgram", "ScriptProgram"}) {
        auto* module = make(type, "LiveProbe"); module->defineControls();
        for (uint8_t i = 0; i < module->controls().count(); ++i) {
            const auto& c = module->controls()[i];
            if (c.type != ControlType::Button) continue;
            ++buttonCount; if (c.aux) ++confirmedCount;
            assert(c.live && !isPersistable(c));
            char json[128]{}; JsonSink sink(json, sizeof(json)); writeControlMetadata(sink, c);
            assert(std::strstr(json, "\"live\":true"));
            assert(bool(std::strstr(json, "\"confirm\":true")) == bool(c.aux));
        }
        delete module;
    }
    assert(buttonCount == 35 && confirmedCount == 8);
    ControlList plain; plain.addButton("notLive");
    char metadata[128]{}; JsonSink metaSink(metadata, sizeof(metadata)); writeControlMetadata(metaSink, plain[0]);
    assert(!std::strstr(metadata, "\"live\""));
    pass("all 35 motor button instances live, confirmation metadata unchanged, nonlive buttons not opted in");

    doc(s,R"({"MotorLayout":{"Hour":{"type":"RotaryLayout"},"Minute":{"type":"RotaryLayout"},"Dial":{"type":"RotaryLayout"},"Clock":{"type":"ClockLayout"}},"MotorDrivers":{"H":{"type":"MotorDriver","layout":"Hour","stepPin":1,"dirPin":2},"M":{"type":"McpwmMotorDriver","layout":"Minute","stepPin":3,"dirPin":4},"D":{"type":"MotorDriver","layout":"Dial","stepPin":5,"dirPin":6}}})");
    step(s,5); auto* h=static_cast<MotorDriverBase*>(s.firstByName("H")); auto* m=static_cast<MotorDriverBase*>(s.firstByName("M")); auto* d=static_cast<MotorDriverBase*>(s.firstByName("D"));
    assert(h->ready()&&m->ready()&&d->ready()); assert(allocations==3); pass("factory, root roles, mixed backend registration");
    for(const char* n:{"H","M","D"}) ok(s,n,"setReference","{\"value\":true}");
    assert(h->referenced()&&m->referenced()&&d->referenced());
    auto r=h->moveAbsoluteDeg(720,100); assert(r.started); step(s,2); assert(service->anyMotionActive());
    assert(s.setControl("Hour","gearRatio",R"({"value":"2.5"})")==R::ReadOnly);
    assert(s.setControl("Hour","invertDirection",R"({"value":true})")==R::ReadOnly);
    assert(s.setControl("H","stepPin","{\"value\":7}")==R::ReadOnly);
    assert(s.setControl("H","stepPin","{\"value\":7}",true)==R::ReadOnly);
    assert(s.setControl("MotorService","enabled","{\"value\":false}")==R::ReadOnly);
    assert(s.setControl("Services","enabled","{\"value\":false}")==R::ReadOnly);
    assert(!applyStateDocument(s,R"({"MotorDrivers":{"H":{"$name":"H2"}}})").ok);
    assert(!applyStateDocument(s,R"({"MotorDrivers":{"H":null}})").ok);
    assert(!applyStateDocument(s,R"({"MotorDrivers":{"H":{"type":"McpwmMotorDriver"}}})").ok);
    assert(!applyStateDocument(s,R"({"MotorLayout":{"Hour":{"degreesPerTurn":"100"}}})",StateSource::Live).ok);
    auto stored=applyStateDocument(s,R"({"MotorDrivers":{"H":{"stepPin":7}}})",StateSource::Stored); assert(stored.skipped && h->stepPin==1);
    assert(!applyStateDocument(s,R"({"MotorDrivers":{"$patch":"replace"}})").ok);
    assert(h->setSpeedMm(120,r.motionId));
    pass("active-motion locks: control, live/stored document, disable, rename, delete, retype, replace; live speed allowed");
    waitIdle(s,service); step(s,2); assert(std::abs(h->rotaryMotorLayout()->position()-720)<0.2);
    assert(dirtyCalls>0); pass("rotary move and dirty hook");
    // Check fractional ratios, pending prepare protection, reference invalidation,
    // logical coordinates, electrical DIR polarity and legacy calibration on both backends.
    static_assert(motorDirectionLevel(1,false)==1 && motorDirectionLevel(-1,false)==0);
    static_assert(motorDirectionLevel(1,true)==0 && motorDirectionLevel(-1,true)==1);
    for (auto* driver : {h,m}) {
        auto* rotary=driver->rotaryMotorLayout();
        const char* layoutName=rotary->name();
        const double original=driver->stepsPerUnit();
        assert(std::abs(original-3200.0/360.0)<1e-9 && !rotary->directionInverted());
        ok(s,layoutName,"gearRatio",R"({"value":"2.5"})");
        assert(!driver->ready()); // cannot move or reference using the old configuration
        step(s,2); assert(driver->ready() && !driver->referenced());
        assert(std::abs(driver->stepsPerUnit()-original*2.5)<1e-9);
        assert(std::abs(rotary->unitsPerTurn()-144.0)<1e-9);
        assert(std::strcmp(text(rotary,"effectiveDegreesPerTurn"),"144")==0);
        ok(s,driver->name(),"setReference",R"({"value":true})");
        assert(driver->moveAbsoluteDeg(90,20).started && lastCommandSteps==2000 && lastDirLevel==1);
        waitIdle(s,service); step(s,2); assert(std::abs(rotary->position()-90)<1e-6);
        ok(s,layoutName,"invertDirection",R"({"value":true})");
        assert(!driver->ready()); step(s,2); assert(driver->ready() && !driver->referenced());
        ok(s,driver->name(),"setReference",R"({"value":true})");
        assert(driver->moveAbsoluteDeg(90,20).started && lastCommandSteps==2000 && lastDirLevel==0);
        waitIdle(s,service); step(s,2); assert(std::abs(rotary->position()-90)<1e-6);
        assert(driver->moveAbsoluteDeg(-90,20).started && lastCommandSteps==-4000 && lastDirLevel==1);
        waitIdle(s,service); step(s,2); assert(std::abs(rotary->position()+90)<1e-6);
        for (const char* invalid : {R"({"value":"0"})", R"({"value":"-1"})", R"({"value":"nan"})", R"({"value":"inf"})", R"({"value":"1x"})"}) {
            ok(s,layoutName,"gearRatio",invalid); step(s,2); assert(!rotary->valid() && !driver->ready() && !driver->referenced());
        }
        ok(s,layoutName,"gearRatio",R"({"value":"1"})");
        ok(s,layoutName,"invertDirection",R"({"value":false})");
        step(s,2); assert(driver->ready() && !driver->referenced() && std::abs(driver->stepsPerUnit()-original)<1e-9);
        ok(s,layoutName,"degreesPerTurn",R"({"value":"180"})"); step(s,2);
        assert(std::abs(driver->stepsPerUnit()-original*2)<1e-9);
        ok(s,layoutName,"degreesPerTurn",R"({"value":"360"})"); step(s,2);
        ok(s,driver->name(),"setReference",R"({"value":true})");
        s.requestPrepareTree(); step(s,2); assert(driver->referenced());
    }
    assert(allocations==3);
    pass("rotary fractional gear ratio, legacy calibration, inversion for both simulated backends, invalid ratio, re-reference and no-op prepare");
    doc(s,R"({"MotorLayout":{"Hour":{"$name":"HourAxis"}},"MotorDrivers":{"H":{"$name":"H2"}}})"); step(s,2);
    assert(h->ready() && h->referenced() && std::strcmp(h->layoutName(),"HourAxis")==0 && allocations==3);
    pass("idle rename preserves physical reference and registration");
    // Rebase after a long, finite movement; actual backend speed/position is simulated.
    auto big=h->moveAbsoluteDeg(120000,180); assert(big.started); waitIdle(s,service); step(s,2);
    MotorStatus status{}; assert(h->getMotorStatus(status)); assert(status.position==0); assert(std::abs(h->rotaryMotorLayout()->position()-120000)<0.2);
    MotionCompletionMm completion{}; assert(h->getMotionCompletion(big.motionId,completion)); pass("idle rebase preserves physical angle and motion completion");
    // Return near zero without unwinding the previous large travel; controller uses equivalent angles.
    doc(s,R"({"Kinematics":{"ClockLayer":{"type":"KinLayer","layoutName":"Clock","masterDriverName":"H2","slaveDriverName":"M","thirdDriverName":"D","Tower":{"type":"Watchtower","Crazy":{"type":"CrazyProgram","crazyDurationSec":2},"Gravity":{"type":"GravityProgram"}}}}})"); step(s,100);
    auto* layer=static_cast<KinematicsLayer*>(s.firstByName("ClockLayer")); auto* tower=s.firstByName("Tower"); auto* gravity=s.firstByName("Gravity"); auto* crazy=s.firstByName("Crazy");
    assert(gravity && crazy && gravity->parent()==tower && crazy->parent()==tower);
    assert(gravity->role()==ModuleRole::MotorProgram && tower->acceptsRole(gravity->role()));
    assert(!service->anyMotionActive() && !MotorProgramLock::held());
    // Adding/enabling a program and loading its state never requests a movement.
    ok(s,"Crazy","enabled",R"({"value":false})"); step(s,5);
    ok(s,"Crazy","enabled",R"({"value":true})"); step(s,5);
    assert(!service->anyMotionActive() && !MotorProgramLock::held());
    ok(s,"Crazy","start",R"({"value":true})");
    ok(s,"Tower","stop",R"({"value":true})"); step(s,5);
    assert(!service->anyMotionActive() && !MotorProgramLock::held());
    ok(s,"Crazy","start",R"({"value":true})"); ok(s,"Gravity","start",R"({"value":true})"); step(s,5);
    assert(!service->anyMotionActive() && !MotorProgramLock::held());
    pass("child role, add/enable without auto-start, queued start cancellation and conflicting requests");
    // Drive the real ControlModule path, including release writes (a Button fires on any scheduler write).
    ok(s,"Control","switch2Target",R"({"value":"Crazy.start"})");
    ok(s,"Control","switch3Target",R"({"value":"Tower.stop"})");
    unsigned surfaceDirty = dirtyCalls;
    control->setValue(SurfaceControl::Switch, 1, 0); step(s, 3);
    assert(!MotorProgramLock::held() && !service->anyMotionActive() && dirtyCalls == surfaceDirty);
    control->setValue(SurfaceControl::Switch, 1, 255);
    assert(dirtyCalls == surfaceDirty); step(s, 3);
    assert(MotorProgramLock::held() && service->anyMotionActive());
    control->setValue(SurfaceControl::Switch, 1, 0); step(s, 1);
    assert(MotorProgramLock::held());
    surfaceDirty = dirtyCalls;
    control->setValue(SurfaceControl::Switch, 2, 255);
    assert(dirtyCalls == surfaceDirty); step(s, 10);
    assert(!MotorProgramLock::held() && !service->anyMotionActive());
    control->setValue(SurfaceControl::Switch, 2, 0); step(s, 3);
    assert(!MotorProgramLock::held() && !service->anyMotionActive());
    pass("ControlModule switch start/stop, release ignored, live button writes do not mark configuration dirty");

    assert(layer->axisCount()==3 && layer->ready() && layer->referenced()); assert(!h->moveAbsoluteDeg(0,20).accepted);
    ok(s,"Tower","hours","{\"value\":3}"); ok(s,"Tower","minutes","{\"value\":0}"); ok(s,"Tower","syncTime","{\"value\":true}"); step(s,150);
    assert(std::strcmp(text(tower,"status"),"Normal")==0); assert(std::abs(h->rotaryMotorLayout()->angle()-90)<1.0);
    assert(std::abs(m->rotaryMotorLayout()->angle())<2.0); pass("three independent axes, ownership and normal tracking");
    unsigned before=moves, p=posMoves, n=negMoves; ok(s,"Crazy","start","{\"value\":true}"); step(s,300);
    assert(moves>before && posMoves>p && negMoves>n); assert(std::strcmp(text(tower,"status"),"Normal")==0);
    pass("crazy movements in both directions and automatic return");
    // Twelve hours of accelerated logical clock time. The scheduler is called at 200 ms intervals,
    // not in real time; no ESP32 timing or mechanical accuracy claim follows from this.
    unsigned checkpointsBefore=dirtyCalls;
    for (unsigned i=0;i<216000;++i) {
        nowUs += 200000; s.tick();
        assert(std::strcmp(text(tower,"status"),"Normal")==0);
    }
    assert(dirtyCalls-checkpointsBefore <= 3*145); // at most roughly one per axis per five minutes
    assert(std::abs(WatchtowerLayout::nearestPosition(h->rotaryMotorLayout()->position(),90)-h->rotaryMotorLayout()->position()) < 2);
    std::printf("PASS: 12 simulated hours in normal mode, %u dirty notifications\n",dirtyCalls-checkpointsBefore);
    ok(s,"Tower","stop","{\"value\":true}"); step(s,100); before=moves; step(s,100); assert(moves==before && !service->anyMotionActive()); pass("stop prevents automatic restart");
    // Real MoonLive code: general finite motion ABI, all eight slots and both host types.
    motionScriptText = moonlive::kMotorProgramTemplate;
    doc(s,R"({"Kinematics":{"ClockLayer":{"Tower":{"Sweep":{"type":"ScriptProgram","motionScript":"Sweep.mls","scriptDurationSec":0}}}}})"); step(s,5);
    auto* sweep = s.firstByName("Sweep"); assert(sweep && static_cast<ScriptProgram*>(sweep)->canStart());
    assert(!service->anyMotionActive() && !MotorProgramLock::held());
    auto* scriptProgram = static_cast<ScriptProgram*>(sweep);
    MotorProgramContext probe{}; probe.count=3; probe.nowUs=1000000; probe.axes[0]={-370.0,100,true}; probe.axes[1]={0,100,true}; probe.axes[2]={0,100,true};
    assert(scriptProgram->begin(probe)); MotorProgramMove request{};
    assert(scriptProgram->nextMove(0,probe,request)==ProgramStep::Move && request.target==-340 && request.speedPercent==20 && !request.pendulum);
    assert(scriptProgram->nextMove(1,probe,request)==ProgramStep::Move && request.target==-30);
    scriptProgram->end();
    before=moves; ok(s,"Sweep","start",R"({"value":true})"); step(s);
    assert(MotorProgramLock::held() && service->anyMotionActive());
    assert(s.setControl("Sweep","scriptMaxDegrees",R"({"value":10})")==R::ReadOnly);
    for (unsigned j=0;j<3000 && MotorProgramLock::held();++j) step(s);
    assert(!MotorProgramLock::held() && moves>=before+18);
    assert(!std::strcmp(text(sweep,"scriptHourMove"),"Settled") && !std::strcmp(text(sweep,"scriptDialMove"),"Settled"));
    ok(s,"Tower","stop",R"({"value":true})"); step(s,100);
    pass("ScriptProgram native sweep, unwrapped rotary targets, three axes, configuration lock and natural completion");
    // Harmonic mode, deliberately settle the other axes, and reload while moving.
    motionScriptText="class Timed { int nextDelta() { if (axis != 0) { return 0; } return 6000; } int moveSpeed() { return 0; } int moveMs() { return 2000; } }";
    s.notifyFileChanged("/moonlive/Sweep.mls"); s.requestPrepareTree(); step(s,4);
    unsigned scriptHarmonic=pendulumMoves; double dialBefore=d->rotaryMotorLayout()->position();
    ok(s,"Sweep","start",R"({"value":true})"); step(s); assert(service->anyMotionActive() && pendulumMoves==scriptHarmonic+1);
    assert(!std::strcmp(text(sweep,"scriptDialMove"),"Settled"));
    s.notifyFileChanged("/moonlive/Unrelated.mls"); step(s); assert(MotorProgramLock::held());
    motionScriptText="class Invalid { int nextDelta() { return 9001; } int moveSpeed() { return 20; } int moveMs() { return 0; } }";
    s.notifyFileChanged("/moonlive/Sweep.mls"); s.requestPrepareTree(); step(s,100);
    assert(!MotorProgramLock::held() && !service->anyMotionActive() && d->rotaryMotorLayout()->position()==dialBefore);
    before=moves; ok(s,"Sweep","start",R"({"value":true})"); step(s,5);
    assert(moves==before && !MotorProgramLock::held() && !std::strcmp(text(tower,"status"),"Script delta outside allowed travel"));
    pass("ScriptProgram harmonic mode, idle dial, controlled reload, unrelated file and excessive delta rejection");
    for (const char* bad : {"class Bad { int nextDelta() { return 3000; } int moveSpeed() { return 101; } int moveMs() { return 0; } }",
                            "class Bad { int nextDelta() { return 3000; } int moveSpeed() { return 20; } int moveMs() { return 249; } }",
                            "class Bad { int nextDelta() { return 3000; } }", "bad syntax"}) {
        motionScriptText=bad; s.notifyFileChanged("/moonlive/Sweep.mls"); s.requestPrepareTree(); step(s,3);
        before=moves; ok(s,"Sweep","start",R"({"value":true})"); step(s,5);
        assert(moves==before && !MotorProgramLock::held() && !service->anyMotionActive());
    }
    doc(s,R"({"Kinematics":{"ClockLayer":{"Tower":{"Sweep":null}}}})"); step(s,3);
    pass("ScriptProgram invalid speed, duration, missing entry and syntax rejection");
    // Gravity uses actual host-generated machine code, not a mock script result.
    ok(s,"Gravity","start","{\"value\":true}"); step(s,5);
    assert(!service->anyMotionActive() && std::strcmp(text(tower,"status"),"Select a valid gravity script first")==0);
    scriptText = moonlive::kGravityTemplate;
    ok(s,"Gravity","gravityScript","{\"value\":\"Gravity.mls\"}"); step(s,5);
    if (gravity->severity() == MoonModule::Severity::Error) std::fprintf(stderr,"Gravity compile: %s\n",gravity->status());
    assert(gravity->severity() != MoonModule::Severity::Error);
    // Prove both signed turning-point answers and distinct per-hand periods execute natively.
    moonlive::MoonLive native;
    assert(native.compile(scriptText.c_str(),moonlive::motorSwingBuiltins(),moonlive::motorSwingSysVars()));
    int32_t next=0, duration=0;
    assert(moonlive::motorSwing(native,0,-18000,72,1800,2400,0,next,duration)&&next==12960&&duration>1800);
    assert(moonlive::motorSwing(native,1,10000,72,1800,2400,1,next,duration)&&next==-7200&&duration>2400);
    for (uint8_t retention : {10, 25, 72, 90}) {
        for (int32_t displacement : {-18000, -10000, 10000, 18000}) {
            assert(moonlive::motorSwing(native,0,displacement,retention,1800,2400,0,next,duration));
            assert(next == -(displacement * retention) / 100);
        }
    }
    assert(moonlive::motorSwing(native,1,25,72,1800,2400,2,next,duration)&&next==0&&duration==1200);
    assert(moonlive::motorSwingHalfPeriod(0,1800,false)==1800);
    assert(moonlive::motorSwingHalfPeriod(9000,1800,false)>1800);
    assert(moonlive::motorSwingHalfPeriod(16500,1800,false)>moonlive::motorSwingHalfPeriod(9000,1800,false));
    assert(moonlive::motorSwingHalfPeriod(18000,10000,false)==10000);
    CoordinatedMotionPlanner::Profile gravityProfile{};
    assert(moonlive::motorSwingProfile({4000,32,1000,100,300,200,500},1800,gravityProfile));
    assert(gravityProfile.speed==632 && gravityProfile.acceleration==200 && gravityProfile.deceleration==200 && gravityProfile.brakeAcceleration==500);
    assert(moonlive::motorSwingProfile({4000,32,10000,100,20000,20000,500},4000,gravityProfile));
    assert(gravityProfile.speed==1570 && gravityProfile.acceleration==1233);
    pass("MoonLive native damping at four settings, both signs, nonlinear period and capped profiles");
    // Existing scripts keep the old six system slots and remain executable.
    assert(native.compile("class Old { int nextAngle() { return -div(displacement * damping, 100); } int swingMs() { return hourHalfMs; } }",
                          moonlive::motorSwingBuiltins(),moonlive::motorSwingSysVars()));
    assert(moonlive::motorSwing(native,0,10000,25,1800,2400,0,next,duration)&&next==-2500&&duration==1800);
    assert(moonlive::motorSwing(native,0,10000,90,1800,2400,0,next,duration)&&next==-9000&&duration==1800);
    pass("legacy Gravity script ABI and damping values preserved");
    // The gravity vocabulary does not contain GPIO or direct service/motor commands.
    assert(!native.compile("class Bad { int nextAngle() { return gpioWrite(1,1); } }",
                          moonlive::motorSwingBuiltins(),moonlive::motorSwingSysVars()));
    native.free();
    ok(s,"Tower","hours","{\"value\":12}"); ok(s,"Tower","minutes","{\"value\":0}");
    ok(s,"Tower","syncTime","{\"value\":true}"); step(s,500);
    ok(s,"Tower","stop","{\"value\":true}"); step(s,100);
    const double oldDial=d->rotaryMotorLayout()->position();
    p=posMoves; n=negMoves; scriptHarmonic=pendulumMoves;
    ok(s,"Gravity","start","{\"value\":true}"); step(s,1);
    // Near twelve o'clock, the first finite swing is >180 degrees. A shortest-path
    // conversion would incorrectly go back over the top instead of through the bottom.
    for (auto* hand : {h,m}) {
        MotorStatus first{}; assert(hand->getMotorStatus(first));
        assert(std::abs(double(first.targetPosition)-first.position)/hand->stepsPerUnit()>180.0);
    }
    assert(pendulumMoves==scriptHarmonic+2);
    assert(std::strncmp(text(gravity,"gravityHourSwing"),"72%:",4)==0);
    assert(std::strncmp(text(gravity,"gravityMinuteSwing"),"72%:",4)==0);
    // Live damping is safe: the current endpoint remains fixed; subsequent swings use the new value.
    MotorStatus activeBefore{}, activeAfter{};
    assert(h->getMotorStatus(activeBefore));
    assert(service->anyMotionActive());
    ok(s,"Gravity","gravityDamping",R"({"value":25})");
    assert(h->getMotorStatus(activeAfter) && activeAfter.targetPosition==activeBefore.targetPosition);
    assert(s.setControl("Gravity","gravityCenterDeg",R"({"value":90})")==R::ReadOnly);
    bool hourUpdated=false, minuteUpdated=false;
    for (unsigned i=0;i<20000 && std::strcmp(text(tower,"status"),"Gravity: settled");++i) {
        step(s);
        hourUpdated |= std::strncmp(text(gravity,"gravityHourSwing"),"25%:",4)==0;
        minuteUpdated |= std::strncmp(text(gravity,"gravityMinuteSwing"),"25%:",4)==0;
    }
    assert(hourUpdated && minuteUpdated);
    pass("live damping takes effect on both next swings without retargeting the active move");
    assert(std::strcmp(text(tower,"status"),"Gravity: settled")==0);
    assert(posMoves>p && negMoves>n);
    assert(std::abs(h->rotaryMotorLayout()->angle()-180)<0.2 && std::abs(m->rotaryMotorLayout()->angle()-180)<0.2);
    assert(d->rotaryMotorLayout()->position()==oldDial);
    before=moves; step(s,100); assert(moves==before && !service->anyMotionActive());
    assert(MotorProgramLock::held() && std::strcmp(text(tower,"activeProgram"),"Gravity")==0);
    assert(s.setControl("Gravity","gravityCenterDeg",R"({"value":90})")==R::ReadOnly);
    assert(s.setControl("MotorService","enabled",R"({"value":false})")==R::ReadOnly);
    assert(s.setControl("Gravity","enabled",R"({"value":false})")==R::ReadOnly);
    assert(!applyStateDocument(s,R"({"Kinematics":{"ClockLayer":{"Tower":{"Gravity":null}}}})",StateSource::Request).ok);
    assert(!applyStateDocument(s,R"({"Kinematics":{"ClockLayer":{"Tower":{"Gravity":{"$name":"OtherGravity"}}}}})",StateSource::Request).ok);
    pass("settled program keeps global configuration, rename and deletion locked");
    pass("first swing through bottom, both directions, damped settlement, stationary dial and hold");
    ok(s,"Tower","normal","{\"value\":true}"); step(s,500);
    assert(std::strcmp(text(tower,"status"),"Normal")==0);
    ok(s,"Gravity","start","{\"value\":true}"); step(s,1);
    assert(service->anyMotionActive());
    ok(s,"Tower","normal","{\"value\":true}"); step(s,500);
    assert(std::strcmp(text(tower,"status"),"Normal")==0);
    pass("controlled return to normal during gravity swing");
    ok(s,"Gravity","start","{\"value\":true}"); step(s,1); assert(service->anyMotionActive());
    // A different script edit must not interrupt this motion mode.
    s.notifyFileChanged("/moonlive/Other.mle"); s.requestPrepareTree(); step(s,1);
    assert(std::strcmp(text(tower,"status"),"Gravity: swinging")==0);
    // Editing the selected script stops the hands before installing the new program.
    scriptText = "class Bad { int nextAngle() { return 20000; } int swingMs() { return 1000; } }";
    s.notifyFileChanged("/moonlive/Gravity.mls"); s.requestPrepareTree(); step(s,100);
    assert(!service->anyMotionActive() && std::strcmp(text(tower,"status"),"Stopped")==0);
    ok(s,"Gravity","start","{\"value\":true}"); step(s,20);
    assert(!service->anyMotionActive() && std::strcmp(text(tower,"status"),"Gravity script or movement rejected")==0);
    scriptText = "bad syntax"; s.notifyFileChanged("/moonlive/Gravity.mls"); s.requestPrepareTree(); step(s,2);
    ok(s,"Gravity","start","{\"value\":true}"); step(s,5);
    assert(!service->anyMotionActive() && gravity->severity()==MoonModule::Severity::Error);
    pass("reload while active, unrelated script edit, invalid target and failed compile");
    scriptText=moonlive::kGravityTemplate; executableMemory=false;
    s.notifyFileChanged("/moonlive/Gravity.mls"); s.requestPrepareTree(); step(s,2);
    ok(s,"Gravity","start","{\"value\":true}"); step(s,5);
    assert(!service->anyMotionActive() && gravity->severity()==MoonModule::Severity::Error);
    executableMemory=true; scriptText += "\n";
    s.notifyFileChanged("/moonlive/Gravity.mls"); s.requestPrepareTree(); step(s,2);
    ok(s,"Tower","normal","{\"value\":true}"); step(s,500);
    ok(s,"Gravity","start","{\"value\":true}"); step(s,1); assert(service->anyMotionActive());
    ok(s,"Tower","stop","{\"value\":true}"); step(s,100);
    before=moves; step(s,100); assert(moves==before&&!service->anyMotionActive());
    pass("executable memory failure, recovery and explicit gravity stop");
    assert(!MotorProgramLock::held() && std::strcmp(text(tower,"activeProgram"),"--")==0);
    ok(s,"Crazy","crazyDurationSec",R"({"value":0})");
    ok(s,"Crazy","crazyPauseMs",R"({"value":5000})");
    ok(s,"Crazy","crazyMinDegrees",R"({"value":90})");
    ok(s,"Crazy","crazyMaxDegrees",R"({"value":90})");
    ok(s,"Crazy","start",R"({"value":true})"); step(s);
    assert(service->anyMotionActive() && MotorProgramLock::held());
    assert(std::strcmp(text(tower,"activeProgram"),"Crazy")==0);
    // Switch directly to Gravity while Crazy is moving. Host stops old IDs first.
    ok(s,"Gravity","start",R"({"value":true})");
    for (unsigned i=0;i<100 && std::strcmp(text(tower,"activeProgram"),"Gravity");++i) step(s);
    assert(std::strcmp(text(tower,"activeProgram"),"Gravity")==0 && MotorProgramLock::held());
    ok(s,"Tower","stop",R"({"value":true})"); step(s,100); assert(!MotorProgramLock::held()&&!service->anyMotionActive());
    pass("direct child-program handoff stops previous IDs before starting new program");
    ok(s,"Crazy","start",R"({"value":true})"); step(s); assert(service->anyMotionActive());
    waitIdle(s,service); step(s); assert(MotorProgramLock::held()&&!service->anyMotionActive());
    assert(s.setControl("Crazy","crazyPauseMs",R"({"value":0})")==R::ReadOnly);
    assert(s.setControl("ClockLayer","layoutName",R"({"value":""})")==R::ReadOnly);
    assert(s.setControl("MotorService","enabled",R"({"value":false})")==R::ReadOnly);
    ok(s,"ClockLayer","stop",R"({"value":true})"); step(s,2);
    before=moves; step(s,400); assert(moves==before&&!MotorProgramLock::held()&&!service->anyMotionActive());
    pass("idle Crazy pause stays locked; layer stop cancels program without restart");
    // Inactive programs are ordinary editable children again.
    doc(s,R"({"Kinematics":{"ClockLayer":{"Tower":{"Crazy":{"$name":"Crazy2"},"Spare":{"type":"CrazyProgram"}}}}})"); step(s,5);
    assert(s.firstByName("Crazy2")==crazy && s.firstByName("Spare") && !service->anyMotionActive());
    doc(s,R"({"Kinematics":{"ClockLayer":{"Tower":{"Spare":null}}}})"); step(s,5);
    assert(!s.firstByName("Spare"));
    pass("stopped child rename, add and removal without motor movement");
    // Exercise the same Stored path used when a migrated Kinematics.json is uploaded.
    doc(s,R"({"Kinematics":{"ClockLayer":{"Tower":{"Crazy2":{"type":"CrazyProgram","$patch":"replace","enabled":true,"crazyPauseMs":4321,"crazySpeedPercent":67},"Gravity":{"type":"GravityProgram","$patch":"replace","enabled":true,"gravityScript":"Gravity.mls","gravityDamping":43}}}}})",StateSource::Stored);
    step(s,5);
    int32_t savedPause=0, savedDamping=0;
    assert(s.getControlWide("Crazy2","crazyPauseMs",savedPause) && savedPause==4321);
    assert(s.getControlWide("Gravity","gravityDamping",savedDamping) && savedDamping==43);
    JsonSink saved; saved.append("{"); writeStateMember(saved,*s.topOfType("Kinematics"),true); saved.append("}");
    assert(!saved.overflowed() && std::strstr(saved.data(),"\"CrazyProgram\"") && std::strstr(saved.data(),"\"GravityProgram\""));
    assert(!std::strstr(saved.data(),"\"activeProgram\"") && !std::strstr(saved.data(),"\"start\""));
    doc(s,saved.data(),StateSource::Stored); step(s,5);
    assert(!service->anyMotionActive()&&!MotorProgramLock::held());
    pass("stored child settings round-trip without saving an active program or auto-starting");
    doc(s,R"({"MotorDrivers":{"M":{"$name":"MinuteMotor"}}})"); step(s,60); assert(std::strcmp(layer->driverName(1),"MinuteMotor")==0 && layer->ready());
    pass("kinematic driver reference follows rename");
    ok(s,"MotorService","enabled","{\"value\":false}"); step(s,2); assert(allocations==0&&!h->ready());
    ok(s,"MotorService","enabled","{\"value\":true}"); step(s,2); assert(allocations==3&&h->ready()); pass("service disable/re-enable releases and restores hardware handles");
    // Add a pair of linear axes, leaving the independent rotary clock stopped.
    doc(s,R"({"MotorLayout":{"X":{"type":"LinearMotorLayout"},"Y":{"type":"LinearMotorLayout"},"Coupling":{"type":"MSLayout","ratio":"-1"}},"MotorDrivers":{"XDrive":{"type":"MotorDriver","layout":"X","stepPin":7,"dirPin":8,"maxSpeedMmPerSec":"20"},"YDrive":{"type":"McpwmMotorDriver","layout":"Y","stepPin":9,"dirPin":10,"maxSpeedMmPerSec":"20"}}})"); step(s,5);
    auto* x=static_cast<MotorDriverBase*>(s.firstByName("XDrive")); auto* y=static_cast<MotorDriverBase*>(s.firstByName("YDrive")); assert(x->ready()&&y->ready());
    ok(s,"XDrive","setReference","{\"value\":true}"); ok(s,"YDrive","setReference","{\"value\":true}");
    auto xMove=x->moveAbsoluteMm(100,5); assert(xMove.started&&xMove.warning==MotionWarning::PositiveEnd); waitIdle(s,service); step(s,2);
    assert(x->linearMotorLayout()->positionMm()<=50 && x->linearMotorLayout()->positionMm()>49);
    assert(x->moveAbsoluteMm(0,5).started); waitIdle(s,service); step(s,2); pass("linear soft limits and inward movement");
    doc(s,R"({"Kinematics":{"Pair":{"type":"KinLayer","layoutName":"Coupling","masterDriverName":"XDrive","slaveDriverName":"YDrive","MS":{"type":"MasterSlave"}}}})"); step(s,60);
    ok(s,"MS","jogForward","{\"value\":true}"); waitIdle(s,service); step(s,5);
    assert(std::abs(x->linearMotorLayout()->positionMm()-10)<0.01 && std::abs(y->linearMotorLayout()->positionMm()+10)<0.01);
    ok(s,"MS","jogReverse","{\"value\":true}"); waitIdle(s,service); step(s,5);
    assert(std::abs(x->linearMotorLayout()->positionMm())<0.01 && std::abs(y->linearMotorLayout()->positionMm())<0.01);
    pass("MasterSlave coordinated forward/reverse with opposite directions");
    // Same child types, but a single bounded master coordinate and a signed affine slave.
    auto* ms = s.firstByName("MS");
    doc(s,R"({"MotorLayout":{"Coupling":{"ratio":"-2","offsetMm":"5"}},"Kinematics":{"Pair":{"MS":{"LinearCrazy":{"type":"CrazyProgram","crazyMinMm":5,"crazyMaxMm":15,"crazyPauseMs":5000},"LinearGravity":{"type":"GravityProgram","gravityScript":"Gravity.mls","gravityCenterMm":25,"gravityDamping":72,"gravityHalfMs":1800}}}}})"); step(s,5);
    auto* lg = s.firstByName("LinearGravity");
    int32_t savedValue = 0;
    assert(s.getControlWide("LinearCrazy","crazyMinMm",savedValue) && savedValue==5);
    assert(s.getControlWide("LinearGravity","gravityCenterMm",savedValue) && savedValue==25);
    assert(!s.getControlWide("LinearCrazy","crazyMinDegrees",savedValue));
    assert(!s.getControlWide("LinearGravity","gravityCenterDeg",savedValue));
    assert(!service->anyMotionActive() && !MotorProgramLock::held());
    ok(s,"MS","resync",R"({"value":true})"); waitIdle(s,service); step(s,2);
    assert(std::abs(y->linearMotorLayout()->position()-5)<.01);
    auto checkPair = [&]() {
        double m = x->linearMotorLayout()->position(), v = y->linearMotorLayout()->position();
        assert(std::abs(v-(-2*m+5))<.1);
        assert(m>=-22.5 && m<=27.5 && v>=-50 && v<=50);
    };
    ok(s,"MS","targetPositionMm",R"({"value":-10})"); ok(s,"MS","cue",R"({"value":true})"); waitIdle(s,service); step(s,2); checkPair();
    ok(s,"LinearGravity","gravityCenterMm",R"({"value":40})"); before=moves;
    ok(s,"LinearGravity","start",R"({"value":true})"); step(s,3);
    assert(moves==before && !MotorProgramLock::held() && !service->anyMotionActive());
    ok(s,"LinearGravity","gravityCenterMm",R"({"value":25})");
    unsigned harmonicBefore=pendulumMoves;
    ok(s,"LinearGravity","start",R"({"value":true})"); step(s);
    assert(service->anyMotionActive() && pendulumMoves==harmonicBefore+2);
    assert(!std::strcmp(text(ms,"activeProgram"),"LinearGravity"));
    // First overshoot crosses the equilibrium but must stop at the slave-derived common limit.
    MotorStatus mx{}, sy{};
    assert(x->getMotorStatus(mx) && y->getMotorStatus(sy));
    const double firstTarget = x->linearMotorLayout()->position() + (double(mx.targetPosition) - mx.position) / x->stepsPerMm();
    const double slaveTarget = y->linearMotorLayout()->position() + (double(sy.targetPosition) - sy.position) / y->stepsPerMm();
    assert(firstTarget>27 && firstTarget<27.5 && slaveTarget>=-50 && std::abs(slaveTarget-(-2*firstTarget+5))<.01);
    ok(s,"LinearGravity","gravityDamping",R"({"value":25})");
    for (unsigned j=0;j<10000 && std::strcmp(text(ms,"status"),"Gravity: settled");++j) {
        step(s);
        if (!service->anyMotionActive()) checkPair();
    }
    if (std::strcmp(text(ms,"status"),"Gravity: settled")) std::fprintf(stderr,"linear Gravity: %s, %s, positions %.6f %.6f\n",text(ms,"status"),text(lg,"gravityMasterSwing"),x->linearMotorLayout()->position(),y->linearMotorLayout()->position());
    assert(!std::strcmp(text(ms,"status"),"Gravity: settled"));
    assert(std::abs(x->linearMotorLayout()->position()-25)<.01 && std::abs(y->linearMotorLayout()->position()+45)<.02);
    assert(MotorProgramLock::held() && !service->anyMotionActive());
    assert(s.setControl("LinearGravity","gravityCenterMm",R"({"value":0})")==R::ReadOnly);
    before=moves; ok(s,"MS","jogForward",R"({"value":true})"); step(s,3); assert(moves==before);
    pass("linear Gravity shared range, negative ratio and offset, harmonic pair, live damping and settled lock");
    ok(s,"LinearCrazy","start",R"({"value":true})"); step(s); assert(service->anyMotionActive());
    waitIdle(s,service); step(s); checkPair(); assert(MotorProgramLock::held());
    assert(s.setControl("LinearCrazy","crazyPauseMs",R"({"value":0})")==R::ReadOnly);
    ok(s,"Pair","stop",R"({"value":true})"); step(s,3); before=moves; step(s,400);
    assert(moves==before && !MotorProgramLock::held() && !service->anyMotionActive());
    pass("linear Crazy starts from settled Gravity, bounded target, paused lock and layer stop");
    ok(s,"LinearCrazy","crazyDurationSec",R"({"value":2})");
    ok(s,"LinearCrazy","start",R"({"value":true})"); step(s,250); checkPair();
    assert(!MotorProgramLock::held() && !service->anyMotionActive() && !std::strcmp(text(ms,"activeProgram"),"--"));
    pass("linear Crazy duration stops rather than returning to a clock mode");
    // Same script binding drives the bounded virtual master axis with a negative ratio and offset.
    motionScriptText = moonlive::kMotorProgramTemplate;
    doc(s,R"({"Kinematics":{"Pair":{"MS":{"LinearScript":{"type":"ScriptProgram","motionScript":"Sweep.mls","scriptDurationSec":0}}}}})"); step(s,4);
    auto* linearScript=s.firstByName("LinearScript"); assert(linearScript && static_cast<ScriptProgram*>(linearScript)->canStart());
    assert(s.getControlWide("LinearScript","scriptMaxMm",savedValue) && savedValue==10);
    assert(!s.getControlWide("LinearScript","scriptMaxDegrees",savedValue));
    before=moves; ok(s,"LinearScript","start",R"({"value":true})"); step(s);
    assert(MotorProgramLock::held() && service->anyMotionActive());
    for (unsigned j=0;j<3000 && MotorProgramLock::held();++j) { step(s); if (!service->anyMotionActive()) checkPair(); }
    assert(!MotorProgramLock::held() && !service->anyMotionActive() && moves==before+12);
    checkPair(); pass("ScriptProgram on MasterSlave: six paired moves with negative ratio and offset");
    // Actual shared limit, independently of the 10 mm configured per-move cap.
    ok(s,"MS","targetPositionMm",R"({"value":25})"); ok(s,"MS","cue",R"({"value":true})"); waitIdle(s,service); step(s,2); checkPair();
    motionScriptText="class Boundary { int nextDelta() { return 300; } int moveSpeed() { return 20; } int moveMs() { return 0; } }";
    s.notifyFileChanged("/moonlive/Sweep.mls"); s.requestPrepareTree(); step(s,4);
    before=moves; ok(s,"LinearScript","start",R"({"value":true})"); step(s,4);
    assert(moves==before && !MotorProgramLock::held() && !service->anyMotionActive());
    assert(!std::strcmp(text(ms,"status"),"Script delta outside allowed travel"));
    // Observe the actual ABI: position, count, axis, type, boundaries, index and time.
    motionScriptText="class Probe { int nextDelta() { if (axis != 0 || axisCount != 1 || linear != 1 || position != 2500 || minDelta != -1000 || maxDelta < 240 || maxDelta > 250 || moveIndex != 0 || elapsedMs != 0) { return 300; } return -300; } int moveSpeed() { return 20; } int moveMs() { return 0; } }";
    s.notifyFileChanged("/moonlive/Sweep.mls"); s.requestPrepareTree(); step(s,4);
    ok(s,"LinearScript","start",R"({"value":true})"); step(s);
    assert(service->anyMotionActive()); waitIdle(s,service); ok(s,"MS","stop",R"({"value":true})"); step(s,4); checkPair();
    assert(std::abs(x->linearMotorLayout()->position()-22)<.01);
    pass("ScriptProgram shared soft limit and all eight ABI slots checked through native script");
    // Performance time counts from begin, including the pause; expiry cannot restart motion.
    motionScriptText="class Forever { int nextDelta() { return -300; } int moveSpeed() { return 20; } int moveMs() { return 0; } }";
    s.notifyFileChanged("/moonlive/Sweep.mls"); s.requestPrepareTree(); step(s,4);
    ok(s,"LinearScript","scriptDurationSec",R"({"value":1})"); ok(s,"LinearScript","scriptPauseMs",R"({"value":5000})");
    before=moves; ok(s,"LinearScript","start",R"({"value":true})"); step(s,100);
    assert(moves==before+2 && !MotorProgramLock::held() && !service->anyMotionActive());
    step(s,300); assert(moves==before+2); checkPair();
    ok(s,"LinearScript","scriptDurationSec",R"({"value":0})"); ok(s,"LinearScript","scriptPauseMs",R"({"value":200})");
    pass("ScriptProgram timeout during pause stops without restarting");
    motionScriptText="class TooFar { int nextDelta() { return 1000000; } int moveSpeed() { return 20; } int moveMs() { return 0; } }";
    s.notifyFileChanged("/moonlive/Sweep.mls"); s.requestPrepareTree(); step(s,4);
    before=moves; ok(s,"LinearScript","start",R"({"value":true})"); step(s,4);
    assert(moves==before && !MotorProgramLock::held() && !service->anyMotionActive());
    motionScriptText="class Harmonic { int nextDelta() { if (moveIndex >= 1) { return 0; } if (minDelta <= -300) { return -300; } return 300; } int moveSpeed() { return 0; } int moveMs() { return 1800; } }";
    s.notifyFileChanged("/moonlive/Sweep.mls"); s.requestPrepareTree(); step(s,4);
    scriptHarmonic=pendulumMoves; ok(s,"LinearScript","start",R"({"value":true})"); step(s);
    assert(service->anyMotionActive() && pendulumMoves==scriptHarmonic+2);
    for (unsigned j=0;j<2000 && MotorProgramLock::held();++j) step(s);
    assert(!MotorProgramLock::held() && !service->anyMotionActive()); checkPair();
    doc(s,R"({"Kinematics":{"Pair":{"MS":{"LinearScript":null}}}})"); step(s,3);
    pass("ScriptProgram linear bounds rejection and paired harmonic execution");
    // Positive ratio, offset, and a direct active-to-active program handoff.
    doc(s,R"({"MotorLayout":{"Coupling":{"ratio":"1","offsetMm":"3"}}})"); step(s,5);
    ok(s,"MS","resync",R"({"value":true})"); waitIdle(s,service); step(s,2);
    assert(std::abs(y->linearMotorLayout()->position()-x->linearMotorLayout()->position()-3)<.01);
    ok(s,"LinearGravity","gravityCenterMm",R"({"value":0})");
    ok(s,"LinearCrazy","crazyDurationSec",R"({"value":0})");
    ok(s,"LinearCrazy","crazyMaxMm",R"({"value":20})"); ok(s,"LinearCrazy","crazyMinMm",R"({"value":20})");
    ok(s,"LinearCrazy","crazySpeedPercent",R"({"value":20})");
    ok(s,"LinearCrazy","start",R"({"value":true})"); step(s,2); assert(service->anyMotionActive());
    ok(s,"LinearGravity","start",R"({"value":true})");
    for (unsigned j=0;j<100 && std::strcmp(text(ms,"activeProgram"),"LinearGravity");++j) step(s);
    assert(!std::strcmp(text(ms,"activeProgram"),"LinearGravity") && MotorProgramLock::held());
    ok(s,"MS","stop",R"({"value":true})"); waitIdle(s,service); step(s,3); before=moves; step(s,200);
    assert(!MotorProgramLock::held() && !service->anyMotionActive() && moves==before);
    assert(std::abs(y->linearMotorLayout()->position()-x->linearMotorLayout()->position()-3)<.1);
    pass("positive ratio and offset, active program handoff and explicit stop without restart");
    // Restore the original geometry and references for subsequent limit/homing tests.
    doc(s,R"({"Kinematics":{"Pair":{"MS":{"LinearCrazy":null,"LinearGravity":null}}},"MotorLayout":{"Coupling":{"ratio":"-1","offsetMm":"0"}}})"); step(s,5);
    ok(s,"MS","resync",R"({"value":true})"); waitIdle(s,service); step(s,2);
    ok(s,"MS","targetPositionMm",R"({"value":0})"); ok(s,"MS","cue",R"({"value":true})"); waitIdle(s,service); step(s,2);
    // Abort a new movement, require invalid references and do not resume automatically.
    ok(s,"MS","jogForward","{\"value\":true}"); step(s,1); assert(service->anyMotionActive());
    ok(s,"MS","abort","{\"value\":true}"); step(s,5); assert(!service->anyMotionActive() && !x->referenced() && !y->referenced());
    pass("abort invalidates both axis references");
    // Configure two independent linear limit inputs, and a continuous rotary index.
    doc(s,R"({"Kinematics":{"Pair":null,"ClockLayer":null}})"); step(s,5);
    doc(s,R"({"MotorLayout":{"X":{"minEndSwitchPin":11,"maxEndSwitchPin":12},"Y":{"minEndSwitchPin":13,"maxEndSwitchPin":14,"endSwitchPolarity":1},"Dial":{"indexSwitchPin":15}}})"); step(s,5);
    assert(x->ready() && y->ready() && d->ready());
    assert(switchConfigured[11] && switchConfigured[12] && switchConfigured[13] && switchConfigured[14] && switchConfigured[15]);
    assert(switchLevel[11] && !switchLevel[13]);
    auto trigger = [](int pin, bool active, bool high=false) { assert(switchConfigured[pin]); switchLevel[pin] = active == high; };
    auto ref = [&](MotorDriverBase* drive) { ok(s,drive->name(),"setReference",R"({"value":true})"); assert(drive->referenced()); };
    auto phase = [&](MotorDriverBase* drive, const char* expected) {
        for (unsigned j=0;j<10000 && std::strcmp(text(drive,"referenceResult"),expected);++j) step(s);
        if (std::strcmp(text(drive,"referenceResult"),expected)) std::fprintf(stderr,"phase %s expected %s got %s\n",drive->name(),expected,text(drive,"referenceResult"));
        assert(!std::strcmp(text(drive,"referenceResult"),expected));
    };
    auto home = [&](MotorDriverBase* drive) { ok(s,drive->name(),"home",R"({"value":true})"); };
    ref(x); trigger(11,true); step(s,2);
    assert(!std::strcmp(text(x->linearMotorLayout(),"minEndSwitch"),"Active"));
    assert(!x->moveAbsoluteMm(-10,5)); assert(!x->moveDelta(-1,200,100)); assert(!x->run(-1,100));
    assert(x->moveAbsoluteMm(10,5).started); waitIdle(s,service); step(s,2);
    trigger(11,false); assert(x->moveAbsoluteMm(-10,5).started); step(s,2); trigger(11,true); step(s,2);
    assert(x->stationary() && !x->referenced()); MotorStatus limitStatus{}; assert(x->getMotorStatus(limitStatus));
    assert(limitStatus.lastCompletion.reason==MotionCompletion::Aborted && limitStatus.lastCompletion.switchHit==MotorSwitch::Minimum);
    assert(!x->moveDelta(-1,100,100)); assert(x->moveDelta(1,100,100)); waitIdle(s,service); step(s,2);
    pass("raw limit input blocks finite and continuous travel toward switch, allows retreat, aborts and invalidates reference");
    trigger(12,true); assert(!x->ready()); assert(!x->moveDelta(1,100,100)); trigger(12,false);
    // Already active: back off first, then approach slowly. Configuration stays locked during debounce.
    home(x); assert(service->anyMotionActive() && !x->stationary() && !x->ready());
    assert(s.setControl("X","minEndSwitchPin",R"({"value":16})")==R::ReadOnly);
    phase(x,"Homing: backoff"); trigger(11,false); phase(x,"Homing: approach"); step(s,2); trigger(11,true);
    phase(x,"Homing complete"); assert(x->referenced() && x->stationary() && !service->anyMotionActive());
    assert(std::abs(x->linearMotorLayout()->position()+50)<1e-9); step(s,3); assert(x->referenced());
    pass("negative homing from asserted switch: backoff, stable release, slow approach and reference");
    // Active-high maximum switch and ordinary search on second backend.
    ok(s,"YDrive","homeDirection",R"({"value":1})"); home(y); phase(y,"Homing: search"); step(s,2); trigger(14,true,true);
    phase(y,"Homing: backoff"); trigger(14,false,true); phase(y,"Homing: approach"); step(s,2); trigger(14,true,true);
    phase(y,"Homing complete"); assert(y->referenced() && std::abs(y->linearMotorLayout()->position()-50)<1e-9);
    pass("positive active-high search and homing on simulated MCPWM backend");
    // Missing/stuck switches and user cancellation never produce a reference.
    trigger(11,false); ok(s,"XDrive","homeSearchDistance",R"({"value":"4"})"); home(x); phase(x,"Home switch not reached"); assert(!x->referenced());
    trigger(11,true); home(x); phase(x,"Homing: backoff"); phase(x,"Home switch not stable"); assert(!x->referenced());
    trigger(11,false); home(x); phase(x,"Homing: search"); ok(s,"XDrive","stop",R"({"value":true})"); waitIdle(s,service); step(s,3);
    assert(!x->referenced() && !std::strcmp(text(x,"referenceResult"),"Homing stopped"));
    home(x); phase(x,"Homing: search"); ok(s,"XDrive","abort",R"({"value":true})"); step(s,3);
    assert(!x->referenced() && !service->anyMotionActive());
    pass("bounded missing-switch search, stuck switch, stop and abort leave position unknown");
    // Continuous index is not an end limit during normal motion.
    ref(d); trigger(15,true); assert(d->moveAbsoluteDeg(90,20).started); waitIdle(s,service); step(s,2); assert(d->referenced());
    trigger(15,false); home(d); phase(d,"Homing: search"); step(s,2); trigger(15,true); phase(d,"Homing: backoff");
    trigger(15,false); phase(d,"Homing: approach"); step(s,2); trigger(15,true); phase(d,"Homing complete");
    assert(d->referenced() && std::abs(d->rotaryMotorLayout()->position())<1e-9); step(s,2); assert(d->referenced());
    pass("continuous rotary index ignores ordinary movement and references only in homing");
    // Cross-motor pin conflict and resource cleanup.
    ok(s,"Y","minEndSwitchPin",R"({"value":11})"); step(s,3); assert(!y->ready() && switchConfigured[11] && !switchConfigured[13]);
    ok(s,"Y","minEndSwitchPin",R"({"value":13})"); step(s,3); assert(y->ready());
    pass("motor GPIO conflict rejected and recovered");
    // Pending GPIO/calibration changes cannot begin homing on the old service configuration.
    ok(s,"XDrive","microsteps",R"({"value":"8"})"); home(x);
    assert(!service->anyMotionActive() && !std::strcmp(text(x,"referenceResult"),"Prepare pending"));
    step(s,3); ok(s,"XDrive","microsteps",R"({"value":"16"})"); step(s,3);
    pass("homing rejects pending calibration changes");
    // A real physical-limit event reaches the existing coordinated-motion fault path.
    trigger(11,false); trigger(12,false); trigger(13,false,true); trigger(14,false,true);
    ref(x); ref(y);
    doc(s,R"({"Kinematics":{"Pair":{"type":"KinLayer","layoutName":"Coupling","masterDriverName":"XDrive","slaveDriverName":"YDrive","MS":{"type":"MasterSlave"}}}})"); step(s,5);
    home(x); assert(!service->anyMotionActive() && !std::strcmp(text(x,"referenceResult"),"Unassign driver before homing"));
    ok(s,"MS","jogForward",R"({"value":true})"); step(s,2); assert(service->anyMotionActive()); trigger(12,true); step(s,5);
    assert(!service->anyMotionActive() && !x->referenced() && !y->referenced());
    pass("claimed-axis homing refused and limit hit aborts coordinated peer");
    trigger(12,false); ref(x); ref(y);
    doc(s,R"({"Kinematics":{"Pair":{"MS":{"LimitGravity":{"type":"GravityProgram","gravityScript":"Gravity.mls","gravityCenterMm":10}}}}})"); step(s,4);
    ok(s,"LimitGravity","start",R"({"value":true})"); step(s,2); assert(service->anyMotionActive() && MotorProgramLock::held());
    trigger(12,true); step(s,6); before=moves; step(s,20);
    assert(!service->anyMotionActive() && !MotorProgramLock::held() && !x->referenced() && !y->referenced() && moves==before);
    pass("physical limit hit during linear Gravity aborts peer and cancels program");
    // Restricted rotary uses end switches, not its stored index assignment.
    ok(s,"Dial","continuousRotation",R"({"value":false})"); step(s,3);
    ok(s,"Dial","minEndSwitchPin",R"({"value":16})"); step(s,3);
    assert(!switchConfigured[15] && switchConfigured[16]); ref(d); trigger(16,true);
    assert(!d->moveAbsoluteDeg(-10,20) && d->moveAbsoluteDeg(10,20).started); waitIdle(s,service); step(s,2);
    pass("restricted rotary selects end switches instead of continuous index");
    s.release(); assert(allocations==0); for (bool configured:switchConfigured) assert(!configured); MoonModule::setDirtyHook(nullptr); pass("scheduler shutdown releases every backend handle");
}
