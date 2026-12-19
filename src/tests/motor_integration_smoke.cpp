// Native test of the actual framework and motor logic; the platform and motor backend are simulated.
#include "motor/MotorModuleTypes.h"
#include "core/module/StateDocument.h"
#include "core/services/Services.h"
#include "platform/platform_net.h"
#include <cassert>
#include <cstdlib>
#include <cstdio>
#include <algorithm>
#include <cmath>

namespace {
uint64_t nowUs = 1000000;
unsigned allocations = 0, dirtyCalls = 0, moves = 0, posMoves = 0, negMoves = 0;
struct SimMotor { int64_t left = 0; bool active = false; bool continuous = false; int dir = 1; uint32_t speed = 0; };
class SimBackend final : public mm::MotorBackend {
public:
    bool init(const mm::MotorConfig&, void*& h) override { h = new SimMotor; ++allocations; return true; }
    bool move(void* h, int32_t steps, uint32_t speed) override {
        auto& m = *static_cast<SimMotor*>(h); if (m.active) return false;
        m.left = steps; m.dir = steps < 0 ? -1 : 1; m.speed = speed; m.active = true; m.continuous = false;
        ++moves; if (steps > 0) ++posMoves; else ++negMoves; return true;
    }
    bool moveProfile(void* h, int32_t n, uint32_t s, const mm::MotionProfile&) override { return move(h,n,s); }
    bool run(void* h, int8_t d, uint32_t speed) override {
        auto& m = *static_cast<SimMotor*>(h); if (m.active) return false;
        m.dir = d; m.speed = speed; m.active = m.continuous = true; return true;
    }
    bool stop(void* h) override { auto& m = *static_cast<SimMotor*>(h); m.continuous = false; m.left = 0; return true; }
    bool abort(void* h) override { *static_cast<SimMotor*>(h) = {}; return true; }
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
uint32_t millis() noexcept { return static_cast<uint32_t>(nowUs / 1000); }
uint32_t micros() noexcept { return static_cast<uint32_t>(nowUs); }
uint64_t uptimeUs() noexcept { return nowUs; }
const BootRecord& bootRecord() { static BootRecord r{}; return r; }
bool TcpConnection::write(const uint8_t*, size_t) { std::abort(); }
}
namespace mm {
MotorBackend* motorBackend(MotorBackendType type) { static SimBackend rmt, mcpwm; return type == MotorBackendType::Rmt ? &rmt : &mcpwm; }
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
    Scheduler s;
    auto* services=make("Services","Services"); auto* service=static_cast<MotorService*>(make("MotorService","MotorService"));
    assert(services->addChild(service)); service->markWiredByCode(); assert(s.addModule(services));
    for (const char* n:{"MotorLayout","MotorDrivers","MotorEffects","Kinematics"}) assert(s.addModule(make(n,n)));
    s.setup(); MoonModule::setDirtyHook([]() noexcept {++dirtyCalls;});
    doc(s,R"({"Services":{"ExtraMotor":{"type":"MotorService"}}})"); step(s,2); assert(MotorService::instance()==service);
    doc(s,R"({"Services":{"ExtraMotor":null}})"); step(s,2); assert(MotorService::instance()==service);
    pass("non-wired service cannot replace the boot singleton");
    doc(s,R"({"MotorLayout":{"Hour":{"type":"RotaryLayout"},"Minute":{"type":"RotaryLayout"},"Dial":{"type":"RotaryLayout"},"Clock":{"type":"ClockLayout"}},"MotorDrivers":{"H":{"type":"MotorDriver","layout":"Hour","stepPin":1,"dirPin":2},"M":{"type":"McpwmMotorDriver","layout":"Minute","stepPin":3,"dirPin":4},"D":{"type":"MotorDriver","layout":"Dial","stepPin":5,"dirPin":6}}})");
    step(s,5); auto* h=static_cast<MotorDriverBase*>(s.firstByName("H")); auto* m=static_cast<MotorDriverBase*>(s.firstByName("M")); auto* d=static_cast<MotorDriverBase*>(s.firstByName("D"));
    assert(h->ready()&&m->ready()&&d->ready()); assert(allocations==3); pass("factory, root roles, mixed backend registration");
    for(const char* n:{"H","M","D"}) ok(s,n,"setReference","{\"value\":true}");
    assert(h->referenced()&&m->referenced()&&d->referenced());
    auto r=h->moveAbsoluteDeg(720,100); assert(r.started); step(s,2); assert(service->anyMotionActive());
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
    doc(s,R"({"MotorLayout":{"Hour":{"$name":"HourAxis"}},"MotorDrivers":{"H":{"$name":"H2"}}})"); step(s,2);
    assert(h->ready() && h->referenced() && std::strcmp(h->layoutName(),"HourAxis")==0 && allocations==3);
    pass("idle rename preserves physical reference and registration");
    // Rebase after a long, finite movement; actual backend speed/position is simulated.
    auto big=h->moveAbsoluteDeg(120000,180); assert(big.started); waitIdle(s,service); step(s,2);
    MotorStatus status{}; assert(h->getMotorStatus(status)); assert(status.position==0); assert(std::abs(h->rotaryMotorLayout()->position()-120000)<0.2);
    MotionCompletionMm completion{}; assert(h->getMotionCompletion(big.motionId,completion)); pass("idle rebase preserves physical angle and motion completion");
    // Return near zero without unwinding the previous large travel; controller uses equivalent angles.
    doc(s,R"({"Kinematics":{"ClockLayer":{"type":"KinLayer","layoutName":"Clock","masterDriverName":"H2","slaveDriverName":"M","thirdDriverName":"D","Tower":{"type":"Watchtower","crazyDurationSec":2}}}})"); step(s,100);
    auto* layer=static_cast<KinematicsLayer*>(s.firstByName("ClockLayer")); auto* tower=s.firstByName("Tower");
    assert(layer->axisCount()==3 && layer->ready() && layer->referenced()); assert(!h->moveAbsoluteDeg(0,20).accepted);
    ok(s,"Tower","hours","{\"value\":3}"); ok(s,"Tower","minutes","{\"value\":0}"); ok(s,"Tower","syncTime","{\"value\":true}"); step(s,150);
    assert(std::strcmp(text(tower,"status"),"Normal")==0); assert(std::abs(h->rotaryMotorLayout()->angle()-90)<1.0);
    assert(std::abs(m->rotaryMotorLayout()->angle())<2.0); pass("three independent axes, ownership and normal tracking");
    unsigned before=moves, p=posMoves, n=negMoves; ok(s,"Tower","crazy","{\"value\":true}"); step(s,300);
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
    // Abort a new movement, require invalid references and do not resume automatically.
    ok(s,"MS","jogForward","{\"value\":true}"); step(s,1); assert(service->anyMotionActive());
    ok(s,"MS","abort","{\"value\":true}"); step(s,5); assert(!service->anyMotionActive() && !x->referenced() && !y->referenced());
    pass("abort invalidates both axis references");
    s.release(); assert(allocations==0); MoonModule::setDirtyHook(nullptr); pass("scheduler shutdown releases every backend handle");
}
