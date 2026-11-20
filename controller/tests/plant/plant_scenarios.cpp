// Component integration only: actual engine/guards, declared ideal peripheral
// and discrete plant. This executable never links the production main task.
#include "plant_model.h"
#include "SharedMcpwmStepEngine.h"
#include "R14SeekInterlock.h"
#include "R14MotionAdmission.h"
#include "R14SixAxisTrajectory.h"
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace {
using plant::require;
auto& engine=SharedMcpwmStepEngine::instance();
int fault_code=0;
void configure() {
    SharedMcpwmStepEngine::MotorConfig cfg[6];
    for(int i=0;i<6;++i){cfg[i].stepPin=10+i;cfg[i].dirPin=i<3?20+i:33+i-3;
        cfg[i].invertDir=(i%2)==1;cfg[i].softLimitMin=-10000;cfg[i].softLimitMax=10000;}
    require(engine.init(cfg),"engine initialization failed");
}
std::array<int32_t,6> counts(){std::array<int32_t,6> c{};for(int i=0;i<6;++i)c[i]=engine.getPosition(i);return c;}
uint64_t edges(){uint64_t n=0;for(const auto& a:plant::axes)n+=a.rising_edges;return n;}
void agree(bool travel=true) {
    require(plant::all_step_low(),"STEP remained high after quiescence");
    for(int i=0;i<6;++i) {
        const auto& a=plant::axes[i];
        require(engine.getPosition(i)==a.pin_steps,"independent pin count disagrees with engine");
        require(engine.getTotalSteps(i)==a.rising_edges,"unsigned edge count disagrees with engine");
        require(a.rising_edges==a.falling_edges,"unpaired modeled STEP edges");
        if(travel)require(a.physical==a.pin_steps,"physical travel differs without an injected fault");
    }
}
void stop_clean() {
    engine.stop();require(!engine.isRunning()&&!plant::timer_running(),"timer did not stop");
    require(!engine.stopTimingFault(),"stop failed to drain within its software budget");
}
// The engine releases steps only once its phase frame is locked, about 4 ms of ticks after
// every start or resume. The scenarios time their checks from the first step, so they wait
// for the lock first (the firmware starts the engine at arm, long before any motion).
void run_until_locked() {
    for(int i=0;i<500 && !engine.frameLocked();++i)plant::run_us(20);
    require(engine.frameLocked(),"phase frame did not lock");
}
void vectors() {
    require(engine.start(),"engine start failed");run_until_locked();
    const int32_t targets[6]={12,-24,36,-48,60,-72};
    for(int i=0;i<6;++i)require(engine.setTarget(i,targets[i]),"vector target rejected");
    plant::run_us(500);stop_clean();agree();
    for(int i=0;i<6;++i)require(plant::axes[i].physical==targets[i],"fixed vector target not reached");
    uint64_t before=edges();engine.resume();plant::run_us(12);
    require(edges()==before,"resume quiet periods emitted a step");
    run_until_locked();require(edges()==before,"frame acquisition emitted a step");
    for(int i=0;i<6;++i)require(engine.setTarget(i,0),"return target rejected");
    plant::run_us(500);stop_clean();agree();
    for(int i=0;i<6;++i)require(plant::axes[i].physical==0 &&
        plant::axes[i].rising_edges==2u*uint64_t(std::abs(targets[i])),"signed round-trip lost travel");
}
r14::SeekInterlock::Inputs inputs(uint64_t now) {
    r14::SeekInterlock::Inputs in{};in.sampled_us=now;
    in.estop_closed=in.field_good=in.bottom_verified=in.calibration_valid=true;
    for(int i=0;i<6;++i){in.hall_closed[i]=plant::hall_closed(i);in.drive_ready[i]=true;in.drive_alarm[i]=plant::axes[i].alarm;}
    return in;
}
void seek(const std::string& name) {
    using Guard=r14::SeekInterlock;Guard guard(50,2000);
    for(int i=0;i<6;++i){plant::axes[i].hall_at=6+2*i;
        require(guard.configure_axis(i,{1,3,20,name=="deadline"?100u:1000u}),"seek configuration failed");}
    if(name=="stall")plant::axes[0].stalled=true;
    if(name=="missed_steps"){plant::axes[0].miss_every=2;plant::axes[0].hall_at=16;}
    if(name=="hall_closed")plant::axes[0].hall_fault=1;
    if(name=="hall_open_boot")plant::axes[0].hall_fault=2;
    if(name=="hall_early")plant::axes[0].hall_at=1;
    if(name=="hall_late")plant::axes[0].hall_at=100;
    if(name=="drive_direction")plant::axes[0].wiring_inverted=true;
    if(name=="physical_limit")plant::axes[0].maximum=4;
    if(name=="deadline")for(auto& a:plant::axes)a.hall_at=5;
    // Seek bounds are counted from a running, locked engine (see run_until_locked).
    if(name!="hall_open_boot"){require(engine.start(),"engine start failed");run_until_locked();}
    const uint64_t t0=plant::cycle/240;
    require(guard.observe(inputs(t0),t0),"initial sample rejected");
    bool armed=guard.request_arm(t0);
    if(name=="hall_open_boot") {
        require(!armed && guard.state()==Guard::DISARMED,"open boot Hall admitted seek");
        plant::run_us(200);require(edges()==0&&!plant::timer_running(),"rejected boot seek started outputs");return;
    }
    require(armed,"explicit test seek request rejected");
    for(int i=0;i<6;++i)require(guard.begin_seek(i,t0),"seek start rejected");
    bool stopped=false;
    for(int round=0;round<60;++round) {
        uint64_t now=plant::cycle/240;auto in=inputs(now);
        if(round>=4) {
            if(name=="estop")in.estop_closed=false;
            if(name=="field_loss")in.field_good=false;
            if(name=="stale")in.sampled_us=0;
            if(name.rfind("alarm_",0)==0)in.drive_alarm[std::stoi(name.substr(6))]=true;
        }
        bool healthy=guard.observe(in,now);
        if(!healthy || guard.state()==Guard::ALL_EDGES_CAPTURED){stopped=true;break;}
        for(int i=0;i<6;++i)if(guard.axis_state(i)==Guard::SEEKING) {
            int sign=(name=="wrong_direction"&&i==0)?-1:1;
            if(!guard.reserve_seek_pulse(i,sign,now)){stopped=true;break;}
            require(engine.setTarget(i,engine.getTarget(i)+sign),"seek target rejected");
        }
        if(stopped)break;
        plant::run_us(20); // settle each reserved edge, then sample independent Hall
    }
    require(stopped,"seek loop exceeded its deterministic budget");
    fault_code=int(guard.fault());
    if(name=="seek") {
        require(guard.state()==Guard::ALL_EDGES_CAPTURED,"healthy plant did not capture all Hall edges");
        for(int i=0;i<6;++i)require(plant::axes[i].physical==6+2*i,"Hall not derived from physical travel");
    } else {
        auto expected=Guard::SEEK_PULSE_LIMIT;
        if(name=="hall_early")expected=Guard::HALL_TOO_EARLY;
        if(name=="wrong_direction")expected=Guard::WRONG_DIRECTION;
        if(name=="estop"||name=="field_loss")expected=Guard::INPUT_LOST;
        if(name=="stale")expected=Guard::CLOCK_OR_INPUT_STALE;
        if(name=="physical_limit"||name.rfind("alarm_",0)==0)expected=Guard::DRIVE_FAULT;
        if(name=="deadline")expected=Guard::SEEK_TIME_LIMIT;
        require(guard.state()==Guard::GLOBAL_FAULT && guard.fault()==expected,"wrong bounded-seek fault reason");
        if(name.rfind("alarm_",0)==0)require(guard.fault_axis()==std::stoi(name.substr(6)),"alarm axis identity lost");
        plant::independent_inhibit(true); // explicit test gate, not main.cpp hardware wiring
    }
    std::array<int64_t,6> physical_before{};for(int i=0;i<6;++i)physical_before[i]=plant::axes[i].physical;
    stop_clean();agree(name=="seek"||name=="wrong_direction"||name=="deadline");
    if(name!="seek") {
        for(int i=0;i<6;++i)require(plant::axes[i].physical==physical_before[i],"modeled inhibit allowed post-fault travel");
        require(!guard.request_arm(plant::cycle/240),"fault recovery implicitly re-armed");
    }
    require(!guard.normal_motion_permitted(),"seek edge capture granted normal motion");
    if(name=="stall")require(plant::axes[0].physical==0 && engine.getPosition(0)==20,"stall was hidden by commanded position");
    if(name=="missed_steps")require(plant::axes[0].physical==10 && engine.getPosition(0)==20,"missed steps were not independent");
    if(name=="drive_direction")require(plant::axes[0].physical==-20,"wrong drive direction not modeled independently");
}
void trajectory() {
    r14::SixAxisTrajectory::AxisLimits limits[6];int32_t start[6]{},target[6]{12,-24,36,-48,60,-72},out[6]{};
    for(auto& l:limits)l={-1000,1000,500,2000,10000};
    r14::SixAxisTrajectory golden;
    require(golden.begin(start,target,limits,0,1000000,10000000),"golden trajectory rejected");
    const int expected[3][6]={{1,-2,3,-3,4,-5},{6,-12,18,-24,30,-36},{11,-22,33,-45,56,-67}};
    for(int q=1;q<=3;++q){require(golden.sample(golden.duration_us()*q/4,out),"golden sample failed");
        for(int i=0;i<6;++i)require(out[i]==expected[q-1][i],"independent quarter-point vector changed");}
    r14::SixAxisTrajectory path;require(path.begin(start,target,limits,0,2000,10000000),"trajectory rejected");
    require(engine.start(),"engine start failed");
    // (not waited for: the first targets are simply held until the frame is locked)
    while(path.state()==r14::SixAxisTrajectory::RUNNING) {
        require(path.sample(plant::cycle/240,out),"trajectory clock/update fault");
        for(int i=0;i<6;++i)require(engine.setTarget(i,out[i]),"trajectory target rejected");
        plant::run_us(1000);
    }
    plant::run_us(40);stop_clean();agree();
    for(int i=0;i<6;++i)require(plant::axes[i].physical==target[i],"trajectory did not reach independent plant");
}
void scenario(const std::string& name) {
    plant::initialize(name=="wrap"?uint64_t(UINT32_MAX)-2000:0);configure();
    if(name=="vectors"||name=="wrap")vectors();
    else if(name=="trajectory")trajectory();
    else if(name=="locked") {
        r14::MotionAdmission<false> admission(50,2000,2000);
        for(int i=0;i<6;++i)require(!admission.configure_axis(i,{1,3,20,1000}),"staging configuration accepted");
        require(!admission.submit_inputs(inputs(0),0)&&!admission.request_operator_arm(0)&&!admission.request_operator_home(0),"staging requests accepted");
        if(admission.normal_motion_permitted()) {require(engine.start(),"engine start failed");engine.setTarget(0,100);}
        plant::run_us(100000);require(edges()==0&&!engine.isRunning()&&!plant::timer_running(),"locked profile emitted STEP");
    } else if(name=="limits") {
        require(!engine.setTarget(0,10001)&&!engine.setTarget(1,-10001)&&!engine.setTarget(2,INT32_MAX),"engine soft limit bypassed");
        require(engine.start(),"engine start failed");plant::run_us(100);stop_clean();agree();require(edges()==0,"rejected targets emitted STEP");
    } else if(name=="poll_mode") {
        // Run-time mode switch: refused before start and while running, interrupt mode
        // unchanged around it, same booking in poll mode, and back.
        const int32_t step[6]={40,-30,20,-10,5,-60};
        auto move=[&](const char* what) {
            run_until_locked();
            for(int i=0;i<6;++i)require(engine.setTarget(i,engine.getPosition(i)+step[i]),"target rejected");
            plant::run_us(600);
            for(int i=0;i<6;++i)require(engine.getPosition(i)==engine.getTarget(i),std::string("target not reached: ")+what);
        };
        require(!engine.setPollMode(true),"poll mode accepted before start");
        require(engine.start(),"engine start failed");
        require(!engine.setPollMode(true) && !engine.pollMode(),"poll mode accepted while running");
        move("interrupt mode");stop_clean();agree();
        const uint64_t irq_entries=plant::isr_entries;
        require(engine.pollBeat()==0,"poll deadman counted in interrupt mode");
        // The poll loop enters 8 model cycles after the period event instead of 72: in the
        // engine's terms 64 cycles sooner after the TEP than the interrupt handler.
        require(!engine.setPollMode(true,480),"poll entry figure of half a period accepted");
        // Poll mode takes the frame from the timer count only.
        uint32_t cal[11];engine.engCal(cal);require(cal[2]==1,"default frame source is not the timer count");
        for(uint32_t src:{0u,2u}) {
            require(engine.setEngCal(cal[0],cal[1],src,cal[3],cal[4]),"frame source refused in interrupt mode");
            require(!engine.setPollMode(true,SMSE_IRQ_ENTRY_TEP_CYC-64) && !engine.pollMode(),"poll mode accepted without the timer-count frame");
        }
        require(engine.setEngCal(cal[0],cal[1],1,cal[3],cal[4]),"frame source 1 refused");
        require(engine.setPollMode(true,SMSE_IRQ_ENTRY_TEP_CYC-64) && engine.pollMode(),"poll mode refused while stopped");
        plant::timing.entry_latency=8;plant::poll=[]{return _smse_poll_step();};
        require(engine.frameBoundary()==(uint32_t)SMSE_TEP_BOUNDARY_CYC+64,"poll frame shift");
        for(uint32_t src:{0u,2u})require(!engine.setEngCal(cal[0],cal[1],src,cal[3],cal[4]),"entry frame accepted in poll mode");
        engine.engCal(cal);require(cal[2]==1,"refused calibration changed the frame source");
        require(!engine.pollServing(),"poll loop serving while stopped");
        uint32_t info[8];engine.pollInfo(info);require(info[7]==1 && info[5]==0,"poll loop state before resume");
        uint64_t before=edges();engine.resume();require(engine.isRunning(),"poll mode did not resume");
        plant::run_us(12);require(edges()==before,"poll resume quiet periods emitted a step");
        require(!engine.setPollMode(false) && engine.pollMode(),"mode changed while running");
        require(engine.pollServing() && engine.pollTvFail()==0,"poll loop not serving after resume");
        move("poll mode");
        const uint32_t beat=engine.pollBeat();
        require(beat>0 && beat==plant::isr_entries-irq_entries,"poll deadman does not count the bodies");
        plant::run_us(100);require(engine.pollBeat()>beat,"poll deadman stands still while running");
        stop_clean();agree();
        engine.pollInfo(info);require(info[7]==1,"poll loop not parked after stop");
        const uint32_t parked=engine.pollBeat();
        plant::run_us(100);require(engine.pollBeat()==parked,"poll loop ran after stop");
        require(!engine.pollServing(),"poll loop serving after stop");
        // stop/resume within poll mode
        engine.resume();move("poll mode after resume");stop_clean();agree();
        // The timer count cannot be read at the start: no lock from the entries, no step,
        // the reading is repeated until it succeeds; then the count is exact as before.
        {
            plant::timer_stuck_until=plant::cycle+40*960;
            engine.resume();require(engine.isRunning(),"poll mode did not resume with a stuck timer count");
            for(int i=0;i<6;++i)require(engine.setTarget(i,engine.getPosition(i)+step[i]),"target rejected");
            const uint64_t quiet=edges();
            plant::run_us(120);
            require(plant::cycle<plant::timer_stuck_until,"stuck stretch too short for the check");
            require(!engine.frameLocked() && engine.pollTvFail()>=2 && edges()==quiet,"poll mode locked or stepped without a timer-count frame");
            const uint32_t fails=engine.pollTvFail();
            plant::run_us(1000);
            require(engine.frameLocked() && engine.pollTvFail()>fails,"poll mode did not lock once the timer count read");
            const uint32_t locked=engine.pollTvFail();
            for(int i=0;i<6;++i)require(engine.getPosition(i)==engine.getTarget(i),"target not reached after the repeated reading");
            plant::run_us(100);require(engine.pollTvFail()==locked,"timer count read again after the lock");
            plant::timer_stuck_until=0;stop_clean();agree();
        }
        // The deadman watcher: trips at the second look in a row that finds the count
        // standing while the loop should serve; not while it moves, not when not serving.
        {
            SmsePollWatch w;
            require(!w.look(true,5) && !w.look(true,6) && !w.look(true,7),"watcher tripped on a moving count");
            require(!w.look(true,7),"watcher tripped at the first standing look");
            require(w.look(true,7),"watcher did not trip at the second standing look");
            require(!w.look(true,7) && w.look(true,7),"watcher did not start over after a trip");
            require(!w.look(false,7) && !w.look(false,7) && !w.look(false,7),"watcher tripped while not serving");
            require(!w.look(true,7) && !w.look(true,8) && !w.look(true,8) && w.look(true,8),"watcher count after a change");
            require(!w.look(true,8) && !w.look(false,8) && !w.look(true,8) && w.look(true,8),"watcher kept its count over a stop");
            SmsePollWatch w3;
            require(!w3.look(true,0,3) && !w3.look(true,0,3) && w3.look(true,0,3),"watcher with three looks");
        }
        // and back
        require(engine.setPollMode(false) && !engine.pollMode(),"interrupt mode refused while stopped");
        plant::timing.entry_latency=72;
        require(engine.frameBoundary()==(uint32_t)SMSE_TEP_BOUNDARY_CYC,"frame not restored");
        const uint32_t last=engine.pollBeat();
        engine.resume();move("interrupt mode again");stop_clean();agree();
        require(engine.pollBeat()==last,"poll loop ran in interrupt mode");
        // A stop() of a stopped engine leaves a request behind that the next resume() must
        // drop (it honours only requests made while it is under way; that case needs a
        // pre-empting task and is not reachable in this model).
        engine.stop();engine.resume();require(engine.isRunning(),"a stop before resume() blocked the resume");
        stop_clean();agree();
        // Fault path, last (the timing fault is latched): the poll loop stops serving while
        // the timer runs and gates are released. The watcher on the other core forces the
        // gates LOW; stop() then finds no drain and no pulses, and no resume is accepted.
        require(engine.setPollMode(true,SMSE_IRQ_ENTRY_TEP_CYC-64),"poll mode refused for the fault path");
        plant::timing.entry_latency=8;
        engine.resume();run_until_locked();
        for(int i=0;i<6;++i)require(engine.setTarget(i,engine.getPosition(i)+(i%2?-5000:5000)),"target rejected");
        plant::run_us(400);
        plant::poll=nullptr;                       // the loop no longer looks
        const uint32_t stalled=engine.pollBeat();
        uint64_t unbooked=edges();
        plant::run_us(200);
        require(engine.pollBeat()==stalled && edges()>unbooked+100,"stalled loop: gates did not stay as last written");
        SmsePollWatch w;
        require(!w.look(engine.pollServing(),engine.pollBeat()),"watcher tripped at once");
        plant::run_us(100);
        require(!w.look(engine.pollServing(),engine.pollBeat()) && w.look(engine.pollServing(),engine.pollBeat()),"watcher did not trip on the stalled loop");
        engine.faultGatesLow();
        plant::run_us(8);unbooked=edges();plant::run_us(200);
        require(edges()==unbooked && plant::all_step_low(),"gates not LOW after the watcher forced them");
        require(engine.stopTimingFault(),"forced gates did not latch the timing fault");
        engine.stop();
        require(!engine.isRunning() && !plant::timer_running() && plant::all_step_low() && !engine.pollServing(),"stop after a stalled loop");
        engine.resume();plant::run_us(100);
        require(!engine.isRunning() && edges()==unbooked,"resume accepted after the poll fault");
    } else if(name=="stop_phases") {
        require(engine.start(),"engine start failed");
        for(uint64_t offset:{0u,71u,72u,240u,480u,720u,954u,955u}) {
            plant::independent_inhibit(false);run_until_locked();
            for(int i=0;i<6;++i)engine.setTarget(i,engine.getPosition(i)+1000);
            plant::run_us(40);plant::advance(offset);
            std::array<int64_t,6> physical_before{};for(int i=0;i<6;++i)physical_before[i]=plant::axes[i].physical;
            plant::note("asynchronous_fault_phase",-1,offset);plant::independent_inhibit(true);
            stop_clean();agree(false);
            for(int i=0;i<6;++i)require(plant::axes[i].physical==physical_before[i],"modeled inhibit allowed in-flight travel");
            uint64_t before=edges();engine.resume();plant::run_us(12);
            require(edges()==before,"phase-specific resume skipped quiet guard");
        }
        stop_clean();
    } else if(name=="stop_resume"||name=="irq_gap"||name=="stop_timeout") {
        require(engine.start(),"engine start failed");run_until_locked();for(int i=0;i<6;++i)engine.setTarget(i,1000);
        plant::run_us(100);
        if(name=="irq_gap"){plant::mask_irq(true);plant::run_us(8);plant::mask_irq(false);plant::run_us(100);}
        if(name=="stop_timeout") {
            plant::independent_inhibit(true);plant::mask_irq(true);engine.stop();
            require(engine.stopTimingFault()&&!engine.isRunning()&&plant::all_step_low(),"masked ISR did not latch stop timing fault");
            uint64_t before=edges();engine.resume();plant::run_us(100);
            require(!engine.isRunning()&&edges()==before,"timing-fault resume was accepted");return;
        }
        stop_clean();agree();
        if(name=="irq_gap")require(engine.isrMissed()>0,"injected interrupt gap did not exercise latch accounting");
        uint64_t before=edges();plant::run_us(100);engine.resume();run_until_locked();plant::run_us(100);
        require(edges()==before,"stop/resume replayed a discarded target");
        for(int i=0;i<6;++i)engine.setTarget(i,engine.getPosition(i)+5);
        plant::run_us(100);stop_clean();agree();
    } else if(name=="pulse_width") {
        // Stage 1a of the 500 kpps plan: the falling-edge compare as a run-time value, 2 us
        // (default) or 1 us. Booking is the same with either; the change is taken only with
        // the engine stopped and drained, never while it runs or after a stop timing fault.
        const auto move=[&](int32_t to,uint64_t width,const char* what) {
            uint64_t narrow[6],rises[6];
            for(int i=0;i<6;++i){narrow[i]=plant::axes[i].narrow_pulses;rises[i]=plant::axes[i].rising_edges;}
            const int32_t from=engine.getPosition(0);
            for(int i=0;i<6;++i)require(engine.setTarget(i,(i%2)?-to:to),"width move target rejected");
            const uint64_t n=uint64_t(std::abs(to-from));
            plant::run_us(4*n+1000);
            for(int i=0;i<6;++i) {
                const auto& a=plant::axes[i];
                require(a.rising_edges-rises[i]==n,std::string(what)+": pulse count");
                require(a.last_width==width,std::string(what)+": pulse width on the pin");
                require(a.narrow_pulses-narrow[i]==(width==240?n:0),std::string(what)+": count of 1 us pulses");
            }
        };
        require(engine.pulseWidthUs()==2,"default width is not 2 us");
        require(!engine.setPulseWidthUs(1) && engine.pulseWidthUs()==2,"width changed before the engine ever ran");
        require(engine.start(),"engine start failed");run_until_locked();
        require(plant::pulse_width_cycles()==480,"modeled default width");
        require(!engine.setPulseWidthUs(1) && !engine.setPulseWidthUs(2),"width change accepted with the engine running");
        move(137,480,"default");
        require(!engine.setPulseWidthUs(1),"width change accepted with the engine running after a move");
        stop_clean();agree();
        for(uint32_t bad:{0u,3u,4u,480u})require(!engine.setPulseWidthUs(bad),"width outside 1 us / 2 us accepted");
        require(engine.pulseWidthUs()==2 && plant::pulse_width_cycles()==480,"a refused width changed the compare");
        // Out narrow.
        require(engine.setPulseWidthUs(1) && engine.pulseWidthUs()==1 && plant::pulse_width_cycles()==240,"1 us refused when stopped and drained");
        engine.resume();run_until_locked();
        move(137+1389,240,"narrow out");
        stop_clean();agree();
        // Back wide.
        require(engine.setPulseWidthUs(2) && engine.pulseWidthUs()==2 && plant::pulse_width_cycles()==480,"2 us refused when stopped and drained");
        engine.resume();run_until_locked();
        move(137,480,"wide back");
        stop_clean();agree();
        // Narrow both ways, then the default again: the count stays exact.
        require(engine.setPulseWidthUs(1),"1 us refused the second time");
        engine.resume();run_until_locked();move(-200,240,"narrow reverse");move(0,240,"narrow home");
        stop_clean();agree();
        for(int i=0;i<6;++i)require(plant::axes[i].physical==0 && engine.getPosition(i)==0,"width round trips lost travel");
        // A stop that did not drain: the gates' history is not known, the width stays.
        engine.resume();run_until_locked();
        plant::independent_inhibit(true);plant::mask_irq(true);engine.stop();
        require(engine.stopTimingFault(),"masked stop did not latch the timing fault");
        require(!engine.setPulseWidthUs(2) && engine.pulseWidthUs()==1,"width change accepted after a stop timing fault");
        return;
    } else seek(name);
}
}
int main(int argc,char** argv) {
    if(argc!=3)return 2;std::string error;
    try{scenario(argv[1]);}catch(const std::exception& e){error=e.what();}
    try{plant::save(argv[2],argv[1],error,counts(),fault_code,engine.stopTimingFault());}catch(const std::exception& e){error=e.what();}
    if(!error.empty()){std::fprintf(stderr,"FAIL %s: %s\n",argv[1],error.c_str());return 1;}
    std::printf("PASS %s: actual engine, independent modeled edges/travel; cycles=%llu\n",argv[1],static_cast<unsigned long long>(plant::cycle));return 0;
}
