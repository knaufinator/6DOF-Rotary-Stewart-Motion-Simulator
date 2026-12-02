// Rev 11 rows of the scenario matrix: telemetry frames (COM:RAW) through the cue stage of the
// firmware source. Included by plant_commission.cpp inside its namespace, after the pose rows.
//
// Two kinds of case:
//  - raw_run<row>: an existing pose row run unchanged in raw mode (preset off, gain 1): every
//    pose goes out as the frame that maps to it, so the row's own checks (ease bound, counts
//    against the IK, counters, states) are applied to a run through the cue path.
//  - cases written here for what only a raw run has: cue settings, stream kind, frame index,
//    washout presets, soft limit, the read-only shadow (COM:CUEDRY).

using Frame=std::array<long,6>;
struct Sent { uint32_t n;Frame f;Row pins;int eng; };
std::vector<Sent> raw_sent;       // every frame the firmware took, with the pin counts 20 ms later
Fields cue_q(){return query("COM:CUE?","CUE:");}
// One 20 ms frame; skip > 0 steps over that many indices first (frames the host did not send).
bool raw_send(const Frame& f,int skip=0) {
    raw_n+=uint32_t(skip);
    const size_t before=lines.size();const uint32_t n=++raw_n;
    command(raw_text(kToken,arm_id,20,n,f.data()));run_ms(20);
    for(size_t i=before;i<lines.size();++i)if(lines[i].rfind("COM:REJECT kind=11",0)==0)return false;
    raw_sent.push_back({n,f,pins(),int(num(status(),"eng"))});
    return true;
}
void cue_begin(const char* preset,const char* cue,const Setup& s=Setup{}) {
    raw_mode=true;raw_preset=preset;raw_cue=cue;raw_sent.clear();begin(s);
}
// A constant frame from its first packet until the stage follows at full gain.
int raw_until_run(const Frame& f,const std::string& what) {
    for(int t=0;t<=cfg.in+cfg.out+3000;t+=20) {
        require(raw_send(f),what+": frame rejected: "+reason());
        const Fields s=status();
        require(num(s,"state")==Model::TRACKING,what+": left tracking: "+s.at("reason"));
        if(num(s,"eng")==kRun && num(s,"g")==1000)return t;
    }
    throw std::runtime_error(what+": stage did not reach RUN");
}
struct DryResult { int32_t peak=0,step=0;long soft=0,lim=0;long far[6]={0,0,0,0,0,0}; };
// The frames the firmware took, again through its read-only shadow (COM:CUEDRY) and through a
// cue stage of this harness. Shadow and harness must agree (3 um / 3 urad), and wherever the
// stage followed at full gain the pins 20 ms after a frame must be at the shadow's counts.
DryResult dry_check(const r14::CueTune& tune,const std::string& what,int tol=2) {
    DryResult out;
    const Fields before=cue_q();
    const Fields r=query("COM:CUEDRY RESET","CUEDRY:reset");
    require(num(r,"gain_milli")==lroundf(tune.gain*1000) && num(r,"hz")==tune.hz,what+": shadow settings");
    float scale[6];raw_scales(scale);
    r14::CueStage pc;pc.start(tune,scale,1000000);
    Row last=kZero;int compared=0;
    for(size_t i=0;i<raw_sent.size();++i) {
        const Sent& s=raw_sent[i];
        char text[200];
        std::snprintf(text,sizeof(text),"COM:CUEDRY %lu %ld %ld %ld %ld %ld %ld",(unsigned long)s.n,s.f[0],s.f[1],s.f[2],s.f[3],s.f[4],s.f[5]);
        const Fields d=query(text,"CUEDRY:n=");
        const char* keys[6]={"x","y","z","roll","pitch","yaw"};
        float pct[6],pose[6];for(int k=0;k<6;++k)pct[k]=float(int32_t(s.f[k]))*1e-3f;
        require(pc.feed(s.n,pct,0,pose),what+": harness cue output not finite");
        Row c;
        for(int k=0;k<6;++k) {
            const long v=num(d,keys[k]),own=lroundf(pose[k]*(k<3?1000.0f:1000000.0f));
            require(std::labs(v-own)<=3,what+": shadow and harness differ on "+keys[k]+" at frame "+std::to_string(s.n)+": "+std::to_string(v)+" against "+std::to_string(own));
            out.far[k]=std::max(out.far[k],std::labs(v));
            c[k]=int32_t(num(d,(std::string("c")+char(48+k)).c_str()));
        }
        out.lim+=num(d,"lim");out.soft=num(d,"soft");
        out.peak=std::max(out.peak,peak(c));
        if(i)out.step=std::max(out.step,apart(c,last));
        last=c;
        // Two frames in RUN in a row: the stage held this frame's pose for its whole 20 ms.
        if(i && s.eng==kRun && raw_sent[i-1].eng==kRun && !num(d,"lim")) {
            ++compared;
            for(int k=0;k<6;++k)if((cfg.mask>>k)&1)require(std::abs(s.pins[k]-c[k])<=tol,what+": axis "+std::to_string(k)+" at "+std::to_string(s.pins[k])+
                " after frame "+std::to_string(s.n)+", the shadow says "+std::to_string(c[k]));
        }
    }
    require(compared>0,what+": no frame to compare with the shadow");
    const Fields after=cue_q();
    for(const char* key:{"n","frames","primes","skips","soft","bound","bad","run"})
        require(num(before,key)==num(after,key),what+std::string(": the shadow changed the live cue stage: ")+key);
    return out;
}
r14::CueTune cue_tune_of(int preset,float gain,float lim=100.0f){r14::CueTune t;t.preset=preset;t.gain=gain;t.lim_pct=lim;t.in_lp_hz=0;t.hz=50;return t;}
void cue_clean(const Fields& c,long primes,const std::string& what) {
    require(num(c,"set")==1 && num(c,"bad")==0 && num(c,"bound")==0,what+": cue counters bad="+c.at("bad")+" bound="+c.at("bound"));
    if(primes>=0)require(num(c,"primes")==primes,what+": primes="+c.at("primes")+", expected "+std::to_string(primes));
}
// An existing pose row in raw mode. P: the primes the row must leave behind (-1: not checked).
template<void (*F)(),int P=-1> void raw_run() {
    raw_mode=true;raw_preset="off";raw_cue="COM:CUE 1000 100000 0 50";
    F();
    const Fields c=cue_q();
    cue_clean(c,P,"raw run");
    require(num(c,"soft")==0,"soft limit reached at gain 1 on a small pose");
    require(num(c,"frames")>0 && c.at("preset")=="off" && num(c,"gain_milli")==1000,"the row did not run through the cue stage");
    note+=std::string(note.empty()?"":" ")+"raw frames="+c.at("frames")+" primes="+c.at("primes")+" skips="+c.at("skips");
}

// start-c01, washout preset: a constant frame is primed to its steady state, so the pre-roll
// shows no pose at all; the profile then moves through the washout.
void c01_washout() {
    cue_begin("race_pro","COM:CUE 1000 100000 0 50");
    const Frame hold={30000,-20000,40000,0,0,0};
    const uint64_t e0=edges();const size_t m=mark(),q=seq_mark();
    const int t=raw_until_run(hold,"pre-roll");
    require(t>=cfg.in-60 && t<=cfg.in+140,"pre-roll took "+std::to_string(t)+" ms");
    require(edges()==e0,"STEP edge during the pre-roll of a constant frame");no_motion(m,"pre-roll");
    gain_monotone(m,"pre-roll");
    require(eng_seq.substr(q)=="012","engagement order during the pre-roll: "+eng_seq.substr(q));
    Fields c=cue_q();
    require(num(c,"primes")==1 && num(c,"run")==1 && c.at("preset")=="race_pro" && num(c,"frames")==long(raw_sent.size()),"cue state after the pre-roll: primes="+c.at("primes")+" frames="+c.at("frames"));
    const size_t m2=mark();
    for(int i=1;i<=100;++i) {
        Frame f=hold;f[2]+=lround(3000*std::sin(2*kPi*i/50.0));f[0]+=lround(2000*std::sin(2*kPi*i/100.0));
        require(raw_send(f),"profile frame rejected");
    }
    for(int i=0;i<5;++i)require(raw_send(hold),"frame rejected");
    counters(0,0,0,"washout run");
    c=cue_q();cue_clean(c,1,"washout run");
    require(num(c,"skips")==0 && num(c,"soft")==0 && num(c,"frames")==long(raw_sent.size()),"cue counters after the profile");
    const DryResult d=dry_check(cue_tune_of(4,1.0f),"washout run");
    require(d.peak>20,"the profile did not move the platform");
    no_snap_window(m2,20,ease_bound(0,1,double(d.step)/20.0),"profile through the washout");
    counts_agree(true);
    park_home(std::max(peak(booked()),1),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="preroll_ms="+std::to_string(t)+" primes=1 peak="+std::to_string(d.peak)+" frame_step="+std::to_string(d.step);
}

// start-c03: no frame is taken before COM:CUE has set the gain; a preset alone is not enough.
void c03_unset() {
    Setup s;s.armed=false;
    raw_mode=true;raw_cue="";begin(s);
    require(num(cue_q(),"set")==0,"cue settings marked set at boot");
    require(request("MCA:preset:off",12),"preset rejected at rest");
    require(num(cue_q(),"set")==0,"a preset alone marked the cue settings set");
    arm();
    const uint64_t e=edges();const size_t m=mark();
    for(int i=0;i<3;++i){require(rejected(pose_text(kUp.data()),8),"frame accepted before COM:CUE");keep();}
    const Fields f=expect(Model::ARMED,"ARMED_AXIS_MASK",1,0,1);
    require(num(f,"eng")==0 && num(f,"g")==0,"stage changed by refused frames");
    require(num(pose_status(),"on")==0,"stage started by a refused frame");
    require(edges()==e,"a refused frame stepped");no_motion(m,"refused frames");
    require(rejected("COM:CUE 1000 100000 0 50",12),"cue settings accepted while armed");
    park_home(0,"park at the reference");end_parked("PARKED_REFERENCE_KEPT");
    require(request("COM:CUE 1000 100000 0 50",12),"cue settings rejected at rest");
    require(num(cue_q(),"set")==1,"cue settings not marked set");
    arm();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"start after COM:CUE");at_counts(c,"pose");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}
// start-c03: axis scales that are not finite give no pose; the arm ends in a named fault.
void c03_scales() {
    raw_mode=true;raw_cue="COM:CUE 1000 100000 0 50";begin();
    no_scales=true;
    const uint64_t e=edges();
    require(rejected(pose_text(kUp.data()),8),"frame accepted with no axis scale");
    expect(Model::FAULT,"CUE_OUTPUT_INVALID");
    require(edges()==e,"a frame with no pose stepped");
    require(!board.pulse,"pulse permission left on after the fault");
    require(num(cue_q(),"bad")==1,"bad frame not counted");
    no_scales=false;
}

// start-c04: one arm streams poses or frames, never both.
void c04_mixed() {
    raw_mode=true;raw_cue="COM:CUE 1000 100000 0 50";begin();
    raw_mode=false;
    Row c=ik_of(kUp);
    engage(kUp,peak(c),"pose run");
    size_t m=mark();
    raw_mode=true;
    for(int i=0;i<3;++i)require(rejected(pose_text(kSkew.data()),8),"frame accepted in an arm that streams poses");
    raw_mode=false;
    stream(kUp.data(),3);
    Fields f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(num(f,"eng")==kRun && num(f,"gaps")==0 && num(f,"jumps")==0,"refused frames disturbed the pose run");
    no_motion(m,"refused frames in a pose run");at_counts(c,"pose");
    Fields q=cue_q();
    require(num(q,"run")==0 && num(q,"frames")==0,"the cue stage ran in a pose arm");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    arm();
    raw_mode=true;
    c=ik_of(kUp);
    engage(kUp,peak(c),"raw run");
    m=mark();
    raw_mode=false;
    for(int i=0;i<3;++i)require(rejected(pose_text(kSkew.data()),8),"pose accepted in an arm that streams frames");
    raw_mode=true;
    stream(kUp.data(),3);
    f=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(num(f,"eng")==kRun && num(f,"gaps")==0 && num(f,"jumps")==0,"refused poses disturbed the raw run");
    no_motion(m,"refused poses in a raw run");at_counts(c,"pose");
    q=cue_q();
    require(num(q,"run")==1 && num(q,"primes")==1,"cue state of the raw arm");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    // The other order across a park: the next arm may stream poses again.
    arm();
    raw_mode=false;
    c=ik_of(kUp);
    engage(kUp,peak(c),"pose run after a raw arm");at_counts(c,"pose");
    require(num(cue_q(),"run")==0,"cue stage marked running in a pose arm");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// start-c05: preset and cue settings are refused from ARM to the end of the park, change
// nothing, and are used by the next start.
void c05_config() {
    raw_mode=true;raw_preset="off";raw_cue="COM:CUE 1000 100000 0 50";begin();
    auto refused=[&](const std::string& what) {
        require(rejected("MCA:preset:race_pro",12),"preset accepted "+what);
        require(rejected("COM:CUE 500 50000 0 50",12),"cue settings accepted "+what);
        const Fields c=cue_q();
        require(c.at("preset")=="off" && num(c,"gain_milli")==1000 && num(c,"lim_mpct")==100000 && num(c,"hz")==50,"refused cue settings changed the settings "+what);
    };
    raw_mode=false;const Row exact=ik_of(kUp);raw_mode=true;
    const Row c=ik_of(kUp);
    refused("while armed");
    const size_t m=mark();
    stream(kUp.data(),6);
    require(num(status(),"eng")==kRampIn,"not ramping in");
    refused("during the ramp in");
    until_run(kUp,cfg.in+1000,"ramp in");
    no_snap(m,ease_bound(peak(c),cfg.in),"ramp in around refused cue settings",true);
    refused("while tracking");
    stream(kUp.data(),2);at_counts(c,"pose");
    park_cmd();run_ms(100);
    refused("while parking");
    park_wait();end_parked("PARKED_REFERENCE_KEPT");
    // At rest: the grammar, then settings the next start uses.
    for(const char* bad:{"MCA:preset:bogus","MCA:ch:heave:gain:1.0","MCA:save"}) {
        const size_t before=lines.size();command(bad);
        require(lines.size()==before+1 && lines.back().rfind("MCA:ERR",0)==0,std::string("no MCA:ERR for ")+bad);
        lines.pop_back();
    }
    expect_err("COM:CUE 2001 100000 0 50");expect_err("COM:CUE 1000 9999 0 50");expect_err("COM:CUE 1000 100001 0 50");
    expect_err("COM:CUE 1000 100000 20001 50");expect_err("COM:CUE 1000 100000 0 49");expect_err("COM:CUE 1000 100000 0 201");
    expect_err("COM:CUE 1000 100000");expect_err("COM:CUE 1000 100000 0 50 1");
    require(request("MCA:preset:gentle",12),"preset rejected at rest");
    Fields q=query("MCA?","MCA:preset=");
    require(q.at("preset")=="gentle,enabled=1,sr=50","MCA? after the preset: "+q.at("preset"));
    require(request("MCA:preset:off",12),"preset rejected at rest");
    q=query("MCA?","MCA:preset=");
    require(q.at("preset")=="off,enabled=0,sr=50","MCA? after the preset: "+q.at("preset"));
    require(request("COM:CUE 500 100000 0 50",12),"cue settings rejected at rest");
    arm();
    Pose twice=kUp;for(float& v:twice)v*=2.0f;
    engage(twice,peak(exact),"start at half gain");
    at_counts(exact,"half gain on a frame of twice the pose",2);
    const Fields g=cue_q();
    require(num(g,"gain_milli")==500 && num(g,"run")==1 && num(g,"primes")==1,"cue settings of the second start");
    park_home(peak(exact),"park");end_parked("PARKED_REFERENCE_KEPT");
}

// stop-and-loss-c04, washout preset: a 64 % one-frame step passes the high-pass and is far
// beyond the jump limit. The stage refuses it and eases; the cue engine keeps stepping.
void sc04_washout() {
    cue_begin("race_pro","COM:CUE 100 100000 0 50");
    Frame f={0,0,0,0,0,0};
    raw_until_run(f,"pre-roll");
    for(int i=0;i<5;++i)require(raw_send(f),"frame rejected");
    const size_t m=mark();
    f[2]=64000;
    require(raw_send(f),"the model refused the frame (the jump is the stage's)");
    Fields s=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(num(s,"eng")==kHold && num(s,"jumps")==1,"step frame not taken as a jump: eng="+s.at("eng")+" jumps="+s.at("jumps"));   // build 41 (was: RAMP_OUT)
    int t=0;
    for(;;t+=20) {
        require(t<cfg.in+cfg.out+4000,"no rejoin after the step frame");
        s=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
        if(num(s,"eng")==kRun)break;
        require(raw_send(f),"frame rejected");
    }
    for(int i=0;i<10;++i)require(raw_send(f),"frame rejected");
    s=status();
    require(num(s,"rejoins")==1 && num(s,"gaps")==0,"counters after the step frame: jumps="+s.at("jumps")+" gaps="+s.at("gaps")+" rejoins="+s.at("rejoins"));
    const Fields c=cue_q();cue_clean(c,1,"step frame");
    require(num(c,"frames")==long(raw_sent.size()) && num(c,"skips")==0,"the cue engine did not keep stepping: frames="+c.at("frames"));
    states_since(m,Model::TRACKING,Model::TRACKING,"step frame and rejoin");
    const DryResult d=dry_check(cue_tune_of(4,0.1f),"step frame");
    require(d.step>int(double(peak(ik_of(kUp)))*0.4),"the step frame was not beyond the jump limit");
    no_snap_window(m,20,ease_bound(d.peak,std::min(cfg.in,cfg.out),1.0),"step frame and rejoin");
    counts_agree(true);
    park_home(std::max(peak(booked()),1),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="jumps="+s.at("jumps")+" rejoins=1 primes=1 step_counts="+std::to_string(d.step)+" rejoin_ms="+std::to_string(t);
}

// stop-and-loss-c05: indices stepped over while the stream is on time are interpolated.
void sc05_off() {
    raw_mode=true;raw_preset="off";raw_cue="COM:CUE 1000 100000 0 50";begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    const size_t m=mark();
    raw_n+=2;stream(kUp.data(),3);
    Fields q=cue_q();
    require(num(q,"skips")==2 && num(q,"primes")==1,"n+3: skips="+q.at("skips")+" primes="+q.at("primes"));
    raw_n+=9;stream(kUp.data(),3);
    q=cue_q();
    require(num(q,"skips")==11 && num(q,"primes")==1,"n+10: skips="+q.at("skips")+" primes="+q.at("primes"));
    counters(0,0,0,"skipped indices");
    require(num(status(),"eng")==kRun,"left RUN on skipped indices");
    no_motion(m,"skipped indices at a constant frame");at_counts(c,"pose");
    cue_clean(q,1,"skipped indices");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="skips=11 primes=1";
}
void sc05_washout() {
    cue_begin("moderate","COM:CUE 300 100000 0 50");
    const Frame zero={0,0,0,0,0,0};
    raw_until_run(zero,"pre-roll");
    const size_t m=mark();
    int i=0;
    auto wave_frame=[&]{Frame f=zero;f[2]=lround(15000*std::sin(2*kPi*i/100.0));f[0]=lround(10000*std::sin(2*kPi*i/160.0));return f;};
    for(;i<40;++i)require(raw_send(wave_frame()),"frame rejected");
    // A host pass 40 ms late: the sample clock has gone on by three.
    run_ms(40);i+=3;
    require(raw_send(wave_frame(),2),"frame rejected after a late pass");
    for(++i;i<90;++i)require(raw_send(wave_frame()),"frame rejected");
    counters(0,0,0,"late pass");
    const Fields q=cue_q();cue_clean(q,1,"late pass");
    require(num(q,"skips")==2 && num(q,"soft")==0,"late pass: skips="+q.at("skips"));
    const DryResult d=dry_check(cue_tune_of(2,0.3f),"late pass");
    no_snap_window(m,20,ease_bound(0,1,double(d.step)/20.0),"late pass");
    counts_agree(true);
    park_home(std::max(peak(booked()),1),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="skips=2 primes=1 gaps=0 frame_step="+std::to_string(d.step);
}

// stop-and-loss-c06: an index that does not advance is dropped (no filter step, no prime, no
// packet); an index more than ten ahead primes the filters, and the frames after that prime are
// withheld until the pose stage has seen a stream gap, so it eases out and rejoins at gain 0.
void sc06_off() {
    raw_mode=true;raw_preset="off";raw_cue="COM:CUE 1000 100000 0 50";begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    const size_t m=mark();
    Fields q=cue_q();
    const long p0=num(q,"primes"),n0=num(q,"n");
    --raw_n;stream(kUp.data(),1);            // the same index again
    raw_n-=5;stream(kUp.data(),1);           // an index that went back
    q=cue_q();
    require(num(q,"primes")==p0 && num(q,"dups")==2 && num(q,"held")==0 && num(q,"n")==n0,
        "repeated and backward index: primes="+q.at("primes")+" dups="+q.at("dups")+" n="+q.at("n"));
    raw_n=uint32_t(n0);stream(kUp.data(),3);
    counters(0,0,0,"dropped indices at a constant frame");
    require(num(status(),"eng")==kRun,"left RUN on a dropped index");
    no_motion(m,"dropped indices at a constant frame");at_counts(c,"pose");
    // Eleven ahead: a prime inside a run.
    const size_t m2=mark();
    raw_n+=10;
    int t=0;
    for(;;t+=20) {
        require(t<cfg.in+cfg.out+4000,"no rejoin after the prime");
        require(send_pose(kUp.data()),"frame rejected");
        const Fields s=status();
        if(t==0)require(num(s,"eng")==kRun && num(s,"jumps")==0,"the frame of the prime reached the stage");
        if(num(s,"eng")==kRun && num(s,"g")==1000 && num(s,"rejoins")==1)break;
    }
    stream(kUp.data(),3);
    q=cue_q();
    require(num(q,"primes")==p0+1 && num(q,"skips")==0 && num(q,"held")>=5 && num(q,"dups")==2,
        "an index eleven ahead: primes="+q.at("primes")+" skips="+q.at("skips")+" held="+q.at("held"));
    counters(1,0,1,"prime inside a run");
    no_snap_window(m2,20,ease_bound(peak(c),std::min(cfg.in,cfg.out)),"prime inside a run");
    at_counts(c,"pose after the rejoin");
    cue_clean(q,-1,"index breaks");
    park_home(peak(c),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="dups=2 no motion; far skip: primes="+q.at("primes")+" held="+q.at("held")+" gaps=1 jumps=0 rejoins=1 rejoin_ms="+std::to_string(t);
}
// A heave sine through race_pro, ending at a crest (cue output far from its steady state).
Frame sc06_sine(int amp_mpct,int gain_milli,int32_t& before) {
    char cue[64];std::snprintf(cue,sizeof(cue),"COM:CUE %d 100000 0 50",gain_milli);
    cue_begin("race_pro",cue);
    Frame f={0,0,0,0,0,0};
    raw_until_run(f,"pre-roll");
    for(int i=1;i<=325;++i){const double w=i<200?0.5-0.5*std::cos(kPi*i/200.0):1.0;f[2]=lround(w*amp_mpct*std::sin(2*kPi*i/100.0));require(raw_send(f),"sine frame rejected");}   // ends at a crest
    const Fields s=status();
    require(num(s,"jumps")==0 && num(s,"gaps")==0 && num(s,"eng")==kRun,"the sine itself was refused: jumps="+s.at("jumps")+" gaps="+s.at("gaps")+" eng="+s.at("eng")+" counts="+std::to_string(peak(booked())));
    before=peak(booked());
    require(before>50,"no cue output to drop");
    return f;
}
// With a washout a prime would drop the cue output to its steady state at once. A repeated or
// backward index is therefore not a prime: the frame is dropped and the run goes on untouched.
void sc06_wash_dup() {
    int32_t before=0;Frame f=sc06_sine(60000,1000,before);
    const long n0=num(cue_q(),"n");
    const size_t m=mark();
    raw_n-=3;
    require(raw_send(f),"frame with an index that went back rejected by the model");
    --raw_n;require(raw_send(f),"frame with a repeated index rejected by the model");
    Fields q=cue_q();
    require(num(q,"primes")==1 && num(q,"dups")==2 && num(q,"n")==n0 && num(q,"held")==0,"index back: primes="+q.at("primes")+" dups="+q.at("dups"));
    // Two frame times with no new pose: the stage holds the last one.
    const int32_t held_at=peak(booked());
    require(std::abs(held_at-before)<=std::max(before/4,8),"the dropped frames moved the platform: "+std::to_string(before)+" to "+std::to_string(held_at));
    raw_n=uint32_t(n0);
    for(int i=326;i<=425;++i){f[2]=lround(60000*std::sin(2*kPi*i/100.0));require(raw_send(f),"sine frame rejected");}
    Fields s=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(num(s,"eng")==kRun,"left RUN after a dropped index");
    counters(0,0,0,"dropped index in a washout run");
    q=cue_q();cue_clean(q,1,"index back");
    require(num(q,"dups")==2 && num(q,"held")==0,"dups="+q.at("dups")+" held="+q.at("held"));
    no_snap_window(m,20,ease_bound(0,1,double(before)*2*kPi/100.0/20.0*1.5),"dropped index in a washout run");
    counts_agree(true);
    park_home(std::max(peak(booked()),1),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="index back and repeat dropped: primes=1 dups=2 gaps=0 jumps=0 counts_before="+std::to_string(before);
}
// A prime inside a washout run (index eleven ahead, in time): whatever its size, the pose stage
// never judges the step by its jump limit: it is a stream gap, eased out and rejoined.
void sc06_wash(int amp_mpct,int gain_milli) {
    int32_t before=0;const Frame f=sc06_sine(amp_mpct,gain_milli,before);
    const size_t m=mark();
    raw_n+=10;
    require(raw_send(f),"frame eleven ahead rejected by the model");
    Fields q=cue_q();
    require(num(q,"primes")==2 && num(q,"held")==1,"index eleven ahead: primes="+q.at("primes")+" held="+q.at("held"));
    Fields s=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(num(s,"jumps")==0 && num(s,"eng")==kRun,"the frame of the prime reached the stage: eng="+s.at("eng")+" jumps="+s.at("jumps"));
    int t=0;
    for(;;t+=20) {
        require(t<cfg.in+cfg.out+4000,"no rejoin after the prime");
        s=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
        if(num(s,"eng")==kRun && num(s,"rejoins")==1)break;
        require(raw_send(f),"frame rejected");
    }
    for(int i=0;i<10;++i)require(raw_send(f),"frame rejected");
    counters(1,0,1,"prime inside a washout run");
    no_snap_window(m,20,ease_bound(before,std::min(cfg.in,cfg.out),1.0),"prime under way");
    require(peak(booked())<=2,"after the prime a constant frame did not settle at its steady state");
    q=cue_q();cue_clean(q,2,"index eleven ahead");
    require(num(q,"held")>=5,"frames after the prime were not withheld: held="+q.at("held"));
    counts_agree(true);
    park_home(std::max(peak(booked()),1),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="prime withheld, eased as a gap: primes=2 held="+q.at("held")+" gaps=1 jumps=0 rejoins=1 counts_before_prime="+std::to_string(before);
}
void sc06_wash_big(){sc06_wash(60000,1000);}
void sc06_wash_small(){sc06_wash(10000,500);}

// stop-and-loss-c08: a gain too high for the frames. The soft limit holds the pose inside lim
// and is counted; inside the arm window nothing clamps and nothing faults.
void sc08_soft() {
    cue_begin("off","COM:CUE 2000 10000 0 50");
    Frame f={0,0,0,0,0,0};
    raw_until_run(f,"pre-roll");
    const size_t m=mark();
    for(int i=0;i<80;++i){f[2]+=250;require(raw_send(f),"frame rejected: "+reason());}
    for(int i=0;i<10;++i)require(raw_send(f),"frame rejected");
    Fields s=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(num(s,"jumps")==0 && num(s,"gaps")==0 && num(s,"eng")==kRun,"soft-limited run left RUN");
    for(int i=0;i<80;++i){f[2]-=250;require(raw_send(f),"frame rejected");}
    for(int i=0;i<5;++i)require(raw_send(f),"frame rejected");
    const Fields q=cue_q();
    require(num(q,"soft")>0 && num(q,"bound")==0 && num(q,"bad")==0 && num(q,"primes")==1 && num(q,"clip")==0,"cue counters: soft="+q.at("soft")+" bound="+q.at("bound")+" clip="+q.at("clip"));
    require(list(q,"peak_mpct")[2]>=39000,"peak cue output before the limit: "+q.at("peak_mpct"));
    const Fields p=pose_status();
    require(num(p,"clamp")==0 && num(p,"lim")==0,"stage counters: clamp="+p.at("clamp")+" lim="+p.at("lim"));
    s=expect(Model::TRACKING,"TRACKING_POSE_IK",1);
    require(num(s,"jumps")==0 && num(s,"gaps")==0,"soft-limited run: jumps="+s.at("jumps"));
    const DryResult d=dry_check(cue_tune_of(0,2.0f,10.0f),"soft limit",4);
    float scale[6];raw_scales(scale);
    require(d.soft>0 && d.far[2]<=lroundf(scale[2]*100.0f) && d.far[2]>=lroundf(scale[2]*80.0f),"pose not held inside the soft limit: "+std::to_string(d.far[2])+" um");
    no_snap_window(m,20,ease_bound(0,1,double(d.step)/20.0),"soft-limited run");
    counts_agree(true);
    park_home(std::max(peak(booked()),1),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="soft="+q.at("soft")+" clamp=0 clip=0 pose_um="+std::to_string(d.far[2])+" limit_um="+std::to_string(lroundf(scale[2]*100.0f));
}
// A cued run that reaches the arm window: the stage clamps the counts (as it always did) and the
// firmware ends the run by itself: it eases home as on COM:PARK and counts the clip.
void sc08_clip() {
    const Pose top={0,0,17.0f,0,0,0};
    Setup st;st.window=peak(ik_of(top))/2;
    cue_begin("off","COM:CUE 2000 10000 0 50",st);
    Frame f={0,0,0,0,0,0};
    raw_until_run(f,"pre-roll");
    const size_t m=mark();
    int sent=0;
    for(;sent<160 && phase()==Model::TRACKING;++sent){f[2]+=125;require(raw_send(f),"frame rejected: "+reason());}
    require(phase()==Model::PARKING,"the run was not parked at the window: "+reason()+" after "+std::to_string(sent)+" frames");
    const std::string why=reason();
    const int32_t top_counts=peak(booked());
    require(top_counts<=st.window && top_counts>=st.window-80,"window clamp: at "+std::to_string(top_counts)+" of "+std::to_string(st.window));
    Fields q=cue_q();
    require(num(q,"clip")==1,"clip="+q.at("clip"));
    // The host streams on, as a host that has not yet read the state would.
    int32_t worst=0;
    for(int i=0;i<1000 && phase()==Model::PARKING;++i){if(f[2]<40000)f[2]+=125;(void)raw_send(f);worst=std::max(worst,peak(booked()));}
    require(worst<=st.window,"a count left the window during the park: "+std::to_string(worst));
    const Fields p=pose_status();
    require(num(p,"clamp")>0,"stage counters: clamp="+p.at("clamp"));
    q=cue_q();
    require(num(q,"clip")==1 && num(q,"bad")==0 && num(q,"bound")==0,"cue counters after the park: clip="+q.at("clip"));
    no_snap_window(m,20,ease_bound(st.window,cfg.out,double(st.window)/(sent*20.0)),"clip and park");
    end_parked("PARKED_REFERENCE_KEPT");
    note="clip=1 clamp="+p.at("clamp")+" parked ("+why+") from "+std::to_string(top_counts)+" counts, window="+std::to_string(st.window)+" after "+std::to_string(sent)+" frames";
}
// A stream whose frame interval is not the period of the cue filters is refused before it starts.
void sc08_interval() {
    cue_begin("race_pro","COM:CUE 117 100000 0 100");
    const Frame f={0,0,1000,0,0,0};
    for(int i=0;i<5;++i)require(!raw_send(f),"a 20 ms frame was taken with the cue filters set for 100 Hz");
    require(num(pose_status(),"on")==0,"stage started by a refused frame");
    require(num(cue_q(),"frames")==0,"a refused frame reached the cue stage");
    park_home(0,"park at the reference");end_parked("PARKED_REFERENCE_KEPT");
    note="20 ms frames at hz=100: COM:REJECT kind=11, frames=0";
}

// stop-and-loss-c10: frames the parser refuses are silence to the cue stage, the stage and the lease.
void sc10_bad() {
    raw_mode=true;raw_preset="off";raw_cue="COM:CUE 1000 100000 0 50";begin();
    const Row c=ik_of(kUp);
    engage(kUp,peak(c),"run");
    const size_t m=mark();
    const long frames=num(cue_q(),"frames");
    const char* bad[]={" 20 9 0 0 100001 0 0 0"," 20 9 0 0 5000 0 0"," 20 0 0 0 5000 0 0 0"," 20 9 0 0 5000 0 0 0 0"," 20 x 0 0 5000 0 0 0"," 20 -1 0 0 5000 0 0 0"};
    // Build 41 (was: the gap eases out, then the host-lost park): the gap holds for as long as only malformed frames
    // come; the commanded park ends it.
    int gap_at=-1,t=20;size_t held=0;
    for(;t<cfg.out+3000;t+=20) {
        expect_err("COM:RAW "+ids()+bad[(t/20)%6]);
        run_ms(20);
        const Fields f=status();
        require(num(f,"state")==Model::TRACKING && f.at("reason")=="TRACKING_POSE_IK","malformed frames ended the run: "+f.at("state")+" "+f.at("reason"));
        if(gap_at<0 && num(f,"eng")==kHold){gap_at=t+20;held=traj.size();}
    }
    require(gap_at>=100 && gap_at<=140,"gap taken "+std::to_string(gap_at)+" ms after the last good frame");
    require(held>0 && held+5<traj.size(),"no hold recorded");no_motion(held,"hold under malformed frames");
    park_cmd();park_wait(30000,false);
    no_snap(m,ease_bound(peak(c),cfg.out),"park under malformed frames");
    const Fields q=cue_q();
    require(num(q,"frames")==frames && num(q,"bad")==0 && num(q,"primes")==1,"a malformed frame reached the cue stage");
    end_parked("PARKED_REFERENCE_KEPT");
    note="gap_ms="+std::to_string(gap_at)+" held, then the commanded park";
}

// cue-eq-01: with the preset off a raw run gives the stage the targets of a pose run of the
// mapped poses. Both runs in one process, one after the other, the same packet times.
void eq_run() {
    raw_mode=true;raw_preset="off";raw_cue="COM:CUE 1000 100000 0 50";begin();
    std::vector<Row> rec[2];
    for(int pass=0;pass<2;++pass) {
        const bool raw=pass==1;
        if(pass){arm();}
        raw_mode=raw;
        auto send=[&](Pose p) {
            if(!raw){long s[6];raw_frame(p.data(),s);raw_pose(s,p.data());}   // the pose the frame maps to
            require(send_pose(p.data()),"packet refused");
        };

        const size_t m=traj.size();
        for(int i=0;i<40;++i)send(kSkew);
        require(num(status(),"eng")==kRun,"not in RUN after the start");
        for(int k=1;k<=12;++k){Pose q;for(int i=0;i<6;++i)q[i]=kSkew[i]+(kTilt[i]-kSkew[i])*float(k)/12.0f;send(q);}
        for(int i=0;i<100;++i){Pose q=kTilt;q[2]+=float(3.0*std::sin(2*kPi*i/50.0));q[3]+=float(0.004*std::sin(2*kPi*i/80.0));q[0]+=float(1.5*std::sin(2*kPi*i/64.0));send(q);}
        for(int i=0;i<5;++i)send(kTilt);
        counters(0,0,0,raw?"raw run":"pose run");
        for(size_t i=m;i<traj.size();++i)rec[pass].push_back(traj[i].c);
        raw_mode=true;
        require(num(cue_q(),"run")==(raw?1:0),"stream kind of the run");
        park_home(peak(booked()),"park");end_parked("PARKED_REFERENCE_KEPT");
    }
    // The two starts need not fall on the same 500 us tick: allow the records one period of offset.
    int best=1<<30,shift=0;int32_t far=0;
    for(int sh=-1;sh<=1;++sh) {
        int worst=0;
        for(size_t i=2;i+2<rec[0].size() && i+2<rec[1].size();++i)worst=std::max(worst,int(apart(rec[0][i],rec[1][size_t(int(i)+sh)])));
        if(worst<best){best=worst;shift=sh;}
    }
    for(const Row& r:rec[1])far=std::max(far,peak(r));
    require(rec[0].size()>3000 && far>500,"the runs were too short or too small to compare");
    require(best<=1,"pose run and raw run differ by "+std::to_string(best)+" counts in one period");
    note="periods="+std::to_string(rec[0].size())+" largest_difference="+std::to_string(best)+" offset_periods="+std::to_string(shift)+" peak="+std::to_string(far);
}

// cue-dry-01: the shadow gives the poses of the live run, and using it mid-run changes nothing.
void dry_live() {
    cue_begin("moderate","COM:CUE 300 100000 0 50");
    const Frame zero={0,0,0,0,0,0};
    raw_until_run(zero,"pre-roll");
    const size_t m=mark();
    for(int i=1;i<=200;++i) {
        Frame f=zero;
        f[0]=lround(20000*std::sin(2*kPi*i/100.0));f[2]=lround(15000*std::sin(2*kPi*i/70.0));
        f[3]=lround(8000*std::sin(2*kPi*i/120.0));f[5]=lround(5000*std::sin(2*kPi*i/90.0));
        require(raw_send(f),"frame rejected");
        if(i==80) {
            // The shadow, used in the middle of the run with other frames.
            const Fields before=cue_q();
            query("COM:CUEDRY RESET","CUEDRY:reset");
            for(int k=1;k<=20;++k){char text[120];std::snprintf(text,sizeof(text),"COM:CUEDRY %d 50000 -50000 %d 0 0 0",k,k*4000);query(text,"CUEDRY:n=");}
            const Fields after=cue_q();
            for(const char* key:{"n","frames","primes","skips","soft","bound","bad"})require(num(before,key)==num(after,key),std::string("the shadow changed the live cue stage: ")+key);
        }
    }
    counters(0,0,0,"run with the shadow in use");
    const Fields q=cue_q();cue_clean(q,1,"run with the shadow in use");
    require(num(q,"frames")==long(raw_sent.size()) && num(q,"skips")==0 && num(q,"soft")==0,"cue counters");
    const DryResult d=dry_check(cue_tune_of(2,0.3f),"shadow against the live run");
    require(d.peak>100,"the run did not move the platform");
    no_snap_window(m,20,ease_bound(0,1,double(d.step)/20.0),"run with the shadow in use");
    expect_err("COM:CUEDRY 0 0 0 0 0 0 0");expect_err("COM:CUEDRY 5 0 0 100001 0 0 0");expect_err("COM:CUEDRY 5 0 0 0");
    counts_agree(true);
    park_home(std::max(peak(booked()),1),"park");end_parked("PARKED_REFERENCE_KEPT");
    note="frames="+q.at("frames")+" peak="+std::to_string(d.peak)+" frame_step="+std::to_string(d.step)+" cue_us="+q.at("cue_us");
}

#define R14_CUE_ROWS \
    {"start-c01","raw_preroll_first_frame_then_profile"},\
    {"start-c02","raw_far_first_frame_preset_off"},\
    {"start-c03","raw_refused_until_cue_set"},\
    {"start-c04","pose_and_raw_not_mixed_in_one_arm"},\
    {"start-c05","cue_config_refused_when_active_used_by_next_start"},\
    {"start-c06","second_raw_run_after_park_no_reference"},\
    {"start-c07","rearm_then_raw_from_held_counts"},\
    {"start-c08","partial_axis_mask_raw"},\
    {"start-c09","raw_wrong_token_or_arm_id"},\
    {"stop-and-loss-c01","park_from_raw_run"},\
    {"stop-and-loss-c02","short_gap_rejoin_raw"},\
    {"stop-and-loss-c03","host_lost_park_raw"},\
    {"stop-and-loss-c04","raw_step_frame_is_jump"},\
    {"stop-and-loss-c05","index_skip_within_gap"},\
    {"stop-and-loss-c06","index_back_or_far_skip"},\
    {"stop-and-loss-c07","stop_estop_fault_in_raw_run"},\
    {"stop-and-loss-c08","soft_limit_reached"},\
    {"stop-and-loss-c09","flapping_host_raw"},\
    {"stop-and-loss-c10","malformed_raw_is_silence"},\
    {"return-and-rejoin-c01","return_during_host_lost_park_raw"},\
    {"return-and-rejoin-c02","return_far_frame_preset_off"},\
    {"return-and-rejoin-c03","raw_during_commanded_park_only_renews_lease"},\
    {"return-and-rejoin-c04","repeated_loss_and_return_raw"},\
    {"return-and-rejoin-c05","return_at_each_point_of_ramp_out_raw"},\
    {"cue-eq-01","raw_preset_off_equals_pose"},\
    {"cue-dry-01","cuedry_matches_live"},

#define R14_CUE_CASES \
    {"start-c01","off_short_ease",raw_run<start02_short,1>},\
    {"start-c01","off_default_ease",raw_run<start02_default,1>},\
    {"start-c01","washout_race_pro",c01_washout},\
    {"start-c02","short_ease",raw_run<start03_short,1>},\
    {"start-c02","default_ease",raw_run<start03_default,1>},\
    {"start-c03","cue_not_set",c03_unset},\
    {"start-c03","scales_not_finite",c03_scales},\
    {"start-c04","both_orders",c04_mixed},\
    {"start-c05","refused_then_used",c05_config},\
    {"start-c06","after_park",raw_run<start14_after_park,1>},\
    {"start-c06","after_host_lost_park",raw_run<start14_after_host_lost_park,1>},\
    {"start-c07","static",raw_run<start18_static,1>},\
    {"start-c07","moving",raw_run<start18_moving,1>},\
    {"start-c07","default_ease",raw_run<start18_default,1>},\
    {"start-c08","mask1",raw_run<start37_mask1,1>},\
    {"start-c08","mask21",raw_run<start37_mask21,1>},\
    {"start-c08","mask42",raw_run<start37_mask42,1>},\
    {"start-c09","ids",raw_run<start32_pose,1>},\
    {"stop-and-loss-c01","short_ease",raw_run<sal02_short,1>},\
    {"stop-and-loss-c01","default_ease",raw_run<sal02_default,1>},\
    {"stop-and-loss-c01","stream_alive",raw_run<rr33_constant,1>},\
    {"stop-and-loss-c02","static",raw_run<sal11_static,2>},\
    {"stop-and-loss-c02","sine",raw_run<sal11_sine,2>},\
    {"stop-and-loss-c02","default_ease",raw_run<sal11_default,2>},\
    {"stop-and-loss-c03","static",raw_run<sal14_static,1>},\
    {"stop-and-loss-c03","sine_peak_speed",raw_run<sal14_sine,1>},\
    {"stop-and-loss-c03","default_ease",raw_run<sal14_default,1>},\
    {"stop-and-loss-c04","preset_off",raw_run<sal19_jump,1>},\
    {"stop-and-loss-c04","washout_step_64",sc04_washout},\
    {"stop-and-loss-c05","preset_off",sc05_off},\
    {"stop-and-loss-c05","washout_late_pass",sc05_washout},\
    {"stop-and-loss-c06","preset_off",sc06_off},\
    {"stop-and-loss-c06","washout_index_back_dropped",sc06_wash_dup},\
    {"stop-and-loss-c06","washout_prime_big_eased_as_gap",sc06_wash_big},\
    {"stop-and-loss-c06","washout_prime_small_eased_as_gap",sc06_wash_small},\
    {"stop-and-loss-c07","stop_at_rest",raw_run<sal27_rest,1>},\
    {"stop-and-loss-c07","stop_moving",raw_run<sal28_moving,1>},\
    {"stop-and-loss-c07","estop_at_rest",raw_run<sal29_rest,1>},\
    {"stop-and-loss-c07","estop_moving",raw_run<sal29_moving,1>},\
    {"stop-and-loss-c07","pulse_lost_at_rest",raw_run<sal35_rest,1>},\
    {"stop-and-loss-c07","pulse_lost_moving",raw_run<sal35_moving,1>},\
    {"stop-and-loss-c07","torque_lost_moving",raw_run<sal37_moving,1>},\
    {"stop-and-loss-c08","gain_2_limit_10",sc08_soft},\
    {"stop-and-loss-c08","window_clip_parks",sc08_clip},\
    {"stop-and-loss-c08","interval_not_cue_period_refused",sc08_interval},\
    {"stop-and-loss-c09","flaps",raw_run<sal23_flaps>},\
    {"stop-and-loss-c10","bad_lines",sc10_bad},\
    {"return-and-rejoin-c01","short_ease",raw_run<rr28_short,2>},\
    {"return-and-rejoin-c01","default_ease",raw_run<rr28_default,2>},\
    {"return-and-rejoin-c02","far",raw_run<rr29_far,2>},\
    {"return-and-rejoin-c02","sine",raw_run<rr29_sine,2>},\
    {"return-and-rejoin-c03","constant",raw_run<rr33_constant,1>},\
    {"return-and-rejoin-c03","walking",raw_run<rr33_walking,1>},\
    {"return-and-rejoin-c03","jump",raw_run<rr33_jump,1>},\
    {"return-and-rejoin-c04","ten_cycles",raw_run<rr35_cycles,11>},\
    {"return-and-rejoin-c05","p01",raw_run<rr32_p01,2>},\
    {"return-and-rejoin-c05","p10",raw_run<rr32_p10,2>},\
    {"return-and-rejoin-c05","p50",raw_run<rr32_p50,2>},\
    {"return-and-rejoin-c05","p90",raw_run<rr32_p90,2>},\
    {"return-and-rejoin-c05","p99",raw_run<rr32_p99,2>},\
    {"cue-eq-01","pose_then_raw",eq_run},\
    {"cue-dry-01","moderate",dry_live},
