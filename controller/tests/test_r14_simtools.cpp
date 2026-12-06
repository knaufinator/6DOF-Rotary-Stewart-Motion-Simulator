// Build 49 host tests (pure logic, no firmware glue): SimTools mode (R14SimTools.h).
//   A  the frame parser: the published string, every way a frame can be bad, resync, blanks, never a part of a frame used.
//   B  values: bit ranges 8..16, the centre, the ends, clamping above the range, the axis map (order, inversion).
//   C  the recipe: allowed verbs only, $T / $A rules, exactly one LIVE line and last, sizes; fill; the stored sum.
//   D  settings: blank = native, load / save, a bad store = native, the packed map.
//   E  the runner's life on a fake board: refusals before a start, the recipe line by line on answers, ARM, LIVE, the frames at
//      the cue rate (FRAME / TICK, the tag), silence -> the ordered end, the app on the port, COM:MODE native, cooldown, the lock.
//   F  the console's bytes: SimTools frames and COBS frames on one stream, with the board's COBS reader rules (CobsTransport.cpp
//      cobs_read_process, cobs.h) and the tap's restart point: the app's frame is decoded after any SimTools traffic; a decimal
//      SimTools stream can never close a COBS frame; binary junk with zero bytes produces no command.
#include "R14SimTools.h"
#include "cobs.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace {
int failures=0,checks=0;
void check(bool ok,const std::string& what){++checks;if(!ok){++failures;std::printf("FAIL: %s\n",what.c_str());}}
using namespace r14st;

int feed_all(Parser& p,const std::string& s,std::vector<std::vector<uint32_t>>& out) {
    int bad=0;uint32_t v[6];
    for(unsigned char c:s){const int r=p.feed(c,v);if(r==1)out.push_back(std::vector<uint32_t>(v,v+6));else if(r<0)++bad;}
    return bad;
}
// ---------------- A ----------------
void test_parser() {
    {
        Parser p;std::vector<std::vector<uint32_t>> f;
        feed_all(p,"2047,2048,0,4095,1,2X",f);
        check(f.empty(),"A1 the first frame after boot is dropped (no start known)");
        feed_all(p,"2047,2048,0,4095,1,2X",f);
        check(f.size()==1 && f[0]==std::vector<uint32_t>({2047,2048,0,4095,1,2}),"A2 a whole frame");
        feed_all(p,"1,2,3,4,5,6X\r\n7,8,9,10,11,12X 13 , 14,15,16,17,18X",f);
        check(f.size()==4 && f[3][0]==13 && f[3][5]==18 && f[2][5]==12,"A3 blanks / CR LF anywhere");
        check(p.bad==0 && p.frames==4,"A4 counters");
    }
    {
        // frames that end in X but are wrong: dropped; the X still starts the next frame
        const char* bad[]={"1,2,3,4,5X","1,2,3,4,5,6,7X","1,2,,4,5,6X",",1,2,3,4,5X","1,2,3,4,5,X","1234567,1,1,1,1,1X"};
        for(const char* b:bad) {
            Parser p;std::vector<std::vector<uint32_t>> f;feed_all(p,"X",f);
            const int nb=feed_all(p,b,f);
            check(f.empty() && nb>0,std::string("A5 bad frame dropped: ")+b);
            feed_all(p,"9,9,9,9,9,9X",f);
            // the bad frame's own X starts the next frame: the frame right after it is taken
            check(f.size()==1,std::string("A6 what follows: ")+b+" -> "+std::to_string(f.size()));
            feed_all(p,"8,8,8,8,8,8X",f);check(!f.empty() && f.back()[0]==8,std::string("A6b taken again after: ")+b);
        }
        // a letter drops the frame; the parser waits for the next X (the bad frame's own), never uses half a frame
        Parser p;std::vector<std::vector<uint32_t>> f;feed_all(p,"X1,2,3,4,5,aX9,9,9,9,9,9X8,8,8,8,8,8X",f);
        check(f.size()==2 && f[0][0]==9 && f[1][0]==8,"A7 after a bad byte: dropped up to its X, the next frames taken");
        Parser q;std::vector<std::vector<uint32_t>> g;feed_all(q,"X1,2,3,a,5,6,7,8,9,10,11,12X",g);
        check(g.empty() && q.bad==1,"A7b no part of a bad frame is used, however long");
    }
    {
        Parser p;std::vector<std::vector<uint32_t>> f;
        std::string bin;for(int i=0;i<256;++i)bin.push_back(char(i));
        feed_all(p,"X"+bin+bin+"1,2,3,4,5,6X",f);
        check(f.empty(),"A8 binary bytes: no frame from them, nor from the frame right after");
        feed_all(p,"1,2,3,4,5,6X",f);check(f.size()==1,"A9 and the next one is taken");
    }
}
// ---------------- B ----------------
void test_values() {
    check(milli_pct(0,12)==-100000 && milli_pct(4095,12)==100000,"B1 12-bit ends");
    check(std::abs(milli_pct(2047,12))<=25 && std::abs(milli_pct(2048,12))<=25,"B2 12-bit centre about 0");
    check(milli_pct(255,8)==100000 && milli_pct(0,8)==-100000 && milli_pct(65535,16)==100000,"B3 8 / 16 bits");
    bool c=false;check(milli_pct(9999,12,&c)==100000 && c,"B4 above the range: clamped, flagged");
    c=false;milli_pct(4095,12,&c);check(!c,"B5 the top value is not a clamp");
    bool mono=true;for(uint32_t v=0;v<4095;++v)if(milli_pct(v+1,12)<milli_pct(v,12))mono=false;
    check(mono,"B6 monotone");
    Settings s;const int8_t id[6]={1,2,3,4,5,6};std::memcpy(s.map,id,6);uint32_t in[6]={0,4095,2048,1024,3072,2047};int32_t out[6];
    check(map_frame(in,s,out)==0 && out[0]==-100000 && out[1]==100000,"B7 identity map");
    {Settings d;check(std::memcmp(d.map,kMap2020,6)==0 && d.map[0]==1 && d.map[1]==-2 && d.map[2]==3 && d.map[3]==5 && d.map[4]==-4 && d.map[5]==6,"B7b the default map is the 2020 order and signs");
     uint32_t f[6]={4095,4095,4095,4095,4095,4095};int32_t o[6];map_frame(f,d,o);
     check(o[0]==100000 && o[1]==-100000 && o[2]==100000 && o[3]==100000 && o[4]==-100000 && o[5]==100000,"B7c 2020: +x surge, +y = left (sway -), +Ry = nose down (pitch -), +Rx = roll +");
     uint32_t g[6]={2048,2048,2048,2048,3000,2048};map_frame(g,d,o);check(o[3]>0 && o[4]==-milli_pct(2048,12) && std::abs(o[4])<=25,"B7d Axis5 feeds roll, Axis4 pitch");}
    s.map[0]=-2;s.map[1]=1;
    map_frame(in,s,out);check(out[0]==-100000 && out[1]==-100000,"B8 swap + invert (surge = -Axis2, sway = Axis1)");
    uint32_t hi[6]={70000,0,0,0,0,0};Settings d;std::memcpy(d.map,id,6);check(map_frame(hi,d,out)==1 && out[0]==100000,"B9 clamped counted");
}
// ---------------- C ----------------
std::vector<std::string> good_lines() {
    return {"MCA:preset:off","COM:CUE 1000 100000 0 100","COM:TUNE 20000 10500 40000 707 1 8 0 0 0 0 3000 3000 100 50000 500000","COM:TILT OFF","COM:CUEAX RESET",
            "COM:CUEMODE FRAME","COM:GOV on 1 use 800 rise 25 tau 30 groups 110222 edge 500 vmax 500000","COM:PADSEL 1","COM:PROFILE $T 1 afda4597",
            "COM:STREAM LIVE $T $A 1 10500 500000 3800 3800 0 50 0 63"};
}
Recipe make(const std::vector<std::string>& l){Recipe r;for(const auto& x:l)r.add(x.c_str());return r;}
void test_recipe() {
    {Recipe r=make(good_lines());check(!r.validate() && r.ok && r.lines==10,std::string("C1 a good recipe: ")+r.why);}
    const char* forbidden[]={"COM:REF $T 63","COM:ARM $T","COM:SEEK6 $T 1 63 1 6000 500 110000 1 120","COM:LIMIT 30","COM:GEAR 1","COM:GEAR CONFIRM 2",
                             "COM:HOMECAL SAVE","COM:CUEAX SAVE","COM:AUTOHOME POWER 1","COM:MODE native","COM:STOP","COM:POSE $T $A 20 0 0 0 0 0 0",
                             "COM:STREAM LIVE DRY $T 1 10500 500000 3800 3800 0 50 0 63","COM:STREAM LIVE $T $A DRY 1","COM:HOMEAFTER 0","COM:ESTOP MODE stop",
                             "COM:SIMTOOLS ERASE","COM:CUELIVE gain 500","COM:RATEMAX 20000","COM:WIDTH 1","COM:PRB ENTER"};
    for(const char* f:forbidden) {
        std::vector<std::string> l=good_lines();l.insert(l.begin()+2,f);
        Recipe r=make(l);check(r.validate()!=nullptr && !r.ok,std::string("C2 refused verb: ")+f);
    }
    {std::vector<std::string> l=good_lines();l.pop_back();Recipe r=make(l);check(r.validate() && !std::strcmp(r.why,"NO_LIVE_LINE"),"C3 no LIVE line");}
    {std::vector<std::string> l=good_lines();std::swap(l[8],l[9]);Recipe r=make(l);check(r.validate() && !std::strcmp(r.why,"LIVE_NOT_LAST"),"C4 LIVE not last");}
    {std::vector<std::string> l=good_lines();l.push_back(l.back());Recipe r=make(l);check(r.validate() && !std::strcmp(r.why,"TWO_LIVE_LINES"),"C5 two LIVE lines");}
    {std::vector<std::string> l=good_lines();l[1]="COM:CUE $A 100000 0 100";Recipe r=make(l);check(r.validate() && !std::strcmp(r.why,"PLACEHOLDER"),"C6 $A outside the LIVE line");}
    {std::vector<std::string> l=good_lines();l[1]="COM:CUE 1000 $X 0 100";Recipe r=make(l);check(r.validate() && !std::strcmp(r.why,"PLACEHOLDER"),"C7 an unknown $");}
    {std::vector<std::string> l=good_lines();l[1]="COM:CUE 1000$T 0 100";Recipe r=make(l);check(r.validate()!=nullptr,"C8 $T glued to a word");}
    {Recipe r;std::string big(kLineMax+1,'a');check(!r.add(big.c_str()),"C9 a line too long");}
    {Recipe r;int n=0;while(r.add("COM:TILT OFF"))++n;check(n==kLinesMax,"C10 at most kLinesMax lines");}
    {Recipe r;check(r.validate() && !std::strcmp(r.why,"EMPTY"),"C11 empty");}
    {std::vector<std::string> l=good_lines();l[3]=std::string("COM:TILT OFF\x01");Recipe r=make(l);check(r.validate() && !std::strcmp(r.why,"NOT_PRINTABLE"),"C12 not printable");}
    char out[256];
    check(fill("COM:STREAM LIVE $T $A 1 10500",11,7,out,sizeof(out)) && !std::strcmp(out,"COM:STREAM LIVE 11 7 1 10500"),"C13 fill");
    check(!fill("COM:PROFILE $T 1 afda4597",4000000000u,0,out,12),"C14 fill refuses what does not fit");
    {Recipe a=make(good_lines());a.validate();Recipe b;b.set(a.text,a.len);check(!b.validate() && b.sum()==a.sum() && b.lines==a.lines,"C15 set from the stored text, same sum");
     Recipe c;std::string t(a.text,size_t(a.len));t[20]^=1;c.set(t.data(),int(t.size()));check(c.sum()!=a.sum(),"C16 a changed byte changes the sum");}
    {std::vector<std::string> l=good_lines();l[8]="COM:PROFILE $T 1 $D";Recipe r=make(l);check(!r.validate(),"C18 $D in the PROFILE line");
     l[1]="COM:CUE $D 100000 0 100";Recipe q=make(l);check(q.validate() && !std::strcmp(q.why,"PLACEHOLDER"),"C19 $D elsewhere refused");}
    check(fill("COM:PROFILE $T 65000 $D",11,0,out,sizeof(out),0xab12cdu) && !std::strcmp(out,"COM:PROFILE 11 65000 00ab12cd"),std::string("C20 fill $D: ")+out);
    {Recipe d;check(default_recipe(d,10417) && d.ok && d.lines==10,"C21 the default recipe is valid");
     char l[kLineMax+1];d.line(0,l);check(!std::strcmp(l,"MCA:preset:off"),"C22 no washout preset");
     d.line(1,l);check(!std::strcmp(l,"COM:CUE 1000 100000 0 100"),"C23 gain 1, soft limit 100 %, no input low-pass, 100 Hz");
     d.line(2,l);check(!std::strcmp(l,"COM:TUNE 20000 10417 0 707 0 8 0 0 0 0 3000 3000 100 50000 500000"),std::string("C24 pose low-pass off, no interpolation: ")+l);
     d.line(3,l);check(!std::strcmp(l,"COM:TILT OFF"),"C25 no tilt");
     d.line(6,l);check(std::string(l).rfind("COM:GOV on 1 use 800 ",0)==0,"C26 the governor on");
     d.line(9,l);check(!std::strcmp(l,"COM:STREAM LIVE $T $A 1 10417 86000 1720 3800 0 50 0 63"),std::string("C27 LIVE line: ")+l);
     Recipe e;default_recipe(e,20833);e.line(2,l);check(std::string(l).find(" 10500 ")!=std::string::npos,"C28 the pose window capped at 10500");}
    check(line_kind("COM:TUNE 1")==7 && line_kind("COM:GOV on 1")==29 && line_kind("COM:PADSEL 1")==19 && line_kind("COM:PROFILE $T 1 x")==43 &&
          line_kind("MCA:preset:off")==12 && line_kind("COM:CUEWASH heave 1 2 3 4 5")==12 && line_kind("COM:LIVECFG w20 1 acc 1 w100 1")==29 &&
          line_kind("COM:LIVE6CFG css 1")==29 && line_kind("COM:CUELIVE x")==0 && line_kind("COM:CUEENV x")==0 && line_kind("COM:PROFILE 11 1 x")==0,"C17 kinds");
}
// ---------------- D ----------------
std::map<std::string,int32_t> mem;
bool mget(const char* k,int32_t* v){auto it=mem.find(k);if(it==mem.end())return false;*v=it->second;return true;}
bool mset(const char* k,int32_t v){mem[k]=v;return true;}
void test_settings() {
    mem.clear();Settings s;
    check(load(mget,s)==ST_NONE && s.mode==M_NATIVE && s.bits==12 && s.end_ms==0 && s.walk_ms==0,"D1 blank: native, defaults (no walk, no end)");
    check(load(nullptr,s)==ST_NONE && s.mode==M_NATIVE,"D2 no store: native");
    Settings w;w.mode=M_SIMTOOLS;w.bits=10;w.map[0]=-3;w.map[2]=1;w.end_ms=0;w.walk_ms=3000;
    check(save_cfg(mset,w) && save_mode(mset,M_SIMTOOLS),"D3 save");
    check(load(mget,s)==ST_OK && s.mode==M_SIMTOOLS && s.bits==10 && s.map[0]==-3 && s.map[2]==1 && s.end_ms==0 && s.walk_ms==3000,"D4 load back");
    {Settings b2;b2.walk_ms=499;check(!b2.valid(),"D4b walk 499 refused");}
    mem["st_bits"]=40;check(load(mget,s)==ST_BAD && s.mode==M_NATIVE,"D5 a bad value: native (never left in SimTools by a broken store)");
    mem["st_bits"]=12;{int8_t twice[6]={1,1,3,4,5,6};mem["st_map"]=pack_map(twice);}
    check(load(mget,s)==ST_BAD && s.mode==M_NATIVE,"D6 a map with an axis twice: bad");
    int8_t m[6]={-6,5,-4,3,-2,1},back[6];unpack_map(pack_map(m),back);check(std::memcmp(m,back,6)==0,"D7 pack / unpack");
    Settings bad;bad.end_ms=999;check(!bad.valid() && !save_cfg(mset,bad),"D8 end_ms 999 refused");
    check(mode_of("native")==0 && mode_of("simtools")==1 && mode_of("SimTools")==-1,"D9 mode names");
}
// ---------------- E: the runner on a fake board ----------------
struct Fake;
Fake* g_cur=nullptr;
struct Fake {
    View v;std::vector<Answer> ans;uint32_t seq=0;std::vector<std::string> sent;Runner r;Recipe rec;int mode=M_SIMTOOLS;
    bool arm_moves=true;   // the fake board reaches ARMED after an accepted COM:ARM
    Fake(){v.phase=kPhOff;v.referenced=true;v.homed=0x3f;v.token=11;v.arm_id=1;rec=make(good_lines());rec.validate();r.recipe=&rec;r.end_ms_=5000;}
    static bool answer_of(int kind,uint32_t after,bool* acc){for(const Answer& a:g_cur->ans)if(a.seq>after && a.kind==kind){*acc=a.accepted;return true;}return false;}
    void answer(int kind,bool acc){Answer a;a.seq=++seq;a.kind=kind;a.accepted=acc;ans.push_back(a);}
    static int kind_of(const std::string& l) {
        if(l.rfind("COM:ARM ",0)==0)return 2;
        if(l.rfind("COM:STREAM LIVE ",0)==0)return 23;
        if(l.rfind("COM:STREAM STOP ",0)==0)return 22;
        if(l.rfind("COM:DISARM ",0)==0)return 6;
        if(l.rfind("COM:RAW",0)==0)return 0;
        if(l.rfind("COM:PROFILE ",0)==0)return 43;
        return line_kind(l.c_str());
    }
    std::string refuse_prefix;   // the fake board refuses lines that start with this (empty: none)
    // One 1 ms pass; the fake board answers the line the runner sent (accept unless refused) and moves its phase.
    std::string pass(bool refuse=false) {
        g_cur=this;r.pass(mode,v,answer_of,seq);std::string l=r.line;
        if(!l.empty()) {
            sent.push_back(l);
            if(!refuse_prefix.empty() && l.rfind(refuse_prefix,0)==0)refuse=true;
            const int k=kind_of(l);
            if(k) {
                answer(k,!refuse);
                if(!refuse && k==2 && arm_moves){v.phase=kPhArmed;v.arm_id++;}
                if(!refuse && k==23){v.phase=kPhStream;v.run_live=true;v.active=true;}
                if(!refuse && (k==22 || k==6)){v.phase=kPhOff;v.run_live=false;v.active=false;}
            }
        }
        v.now+=1000;return l;
    }
    void frame(){int32_t s[6]={1000,-2000,3000,0,0,500};r.on_frame(v.now,s,0);}
    void step(bool data,bool refuse=false){if(data && v.now%10000==0)frame();pass(refuse);}
    void run(int ms,bool data){for(int t=0;t<ms;++t)step(data);}
    int count(const char* p) const {int n=0;for(const auto& s:sent)if(s.rfind(p,0)==0)++n;return n;}
    std::string last(const char* p) const {std::string x;for(const auto& s:sent)if(s.rfind(p,0)==0)x=s;return x;}
};
void test_runner() {
    {
        Fake f;f.run(100,false);
        check(f.r.state==S_IDLE && !std::strcmp(f.r.why,"NO_DATA") && f.sent.empty(),"E1 no data: idle, nothing sent");
        f.v.homed=0x1f;f.run(200,true);check(f.sent.empty() && !std::strcmp(f.r.why,"NEEDS_HOME"),"E2 not homed: refused, nothing sent");
        f.v.homed=0x3f;f.v.estop=true;f.run(50,true);check(f.sent.empty() && !std::strcmp(f.r.why,"ESTOP"),"E3 E-stop");
        f.v.estop=false;f.v.alarms=0x3f;f.run(50,true);check(f.sent.empty() && !std::strcmp(f.r.why,"DRIVES_OFF"),"E4 drives off");
        f.v.alarms=0x02;f.run(50,true);check(f.sent.empty() && !std::strcmp(f.r.why,"DRIVE_ALARM"),"E5 drive alarm");
        f.v.alarms=0;f.v.setup="NO_RECIPE";f.run(50,true);check(f.sent.empty() && !std::strcmp(f.r.why,"NO_RECIPE"),"E6 setup refusal");
        f.v.setup=nullptr;f.v.ah_busy=true;f.run(50,true);check(f.sent.empty() && !std::strcmp(f.r.why,"AUTOHOME_BUSY"),"E7 autohome busy");
        f.v.ah_busy=false;f.v.phase=kPhArmed;f.run(50,true);check(f.sent.empty() && !std::strcmp(f.r.why,"NOT_AT_REST"),"E8 not at rest");
        f.v.phase=kPhOff;f.v.engine_busy=true;f.run(50,true);check(f.sent.empty() && !std::strcmp(f.r.why,"NOT_AT_REST"),"E8b engine busy (a walk home)");
        f.v.engine_busy=false;
        // a start: the recipe line by line (each after its answer), $T filled, then ARM, then LIVE with the arm id
        f.run(300,true);
        check(f.sent.size()>=11 && f.sent[0]=="MCA:preset:off" && f.sent[8]=="COM:PROFILE 11 1 afda4597" && f.sent[9]=="COM:ARM 11" &&
              f.sent[10]=="COM:STREAM LIVE 11 2 1 10500 500000 3800 3800 0 50 0 63","E9 the start sequence: "+(f.sent.size()>10?f.sent[10]:std::string("short")));
        check(f.r.state==S_RUN && f.r.runs==1,"E10 running");
        // frames: one COM:RAW per 10 ms (FRAME, 100 Hz) with interval 10, the newest sample
        const int r0=f.count("COM:RAW ");f.run(1000,true);const int nraw=f.count("COM:RAW ")-r0;
        check(nraw>=99 && nraw<=101,"E11 100 frames a second, got "+std::to_string(nraw));
        const std::string last=f.last("COM:RAW ");
        check(last.rfind("COM:RAW 11 2 10 ",0)==0 && last.find(" 1000 -2000 3000 0 0 500")!=std::string::npos,"E12 the frame: "+last);
        // silence: nothing sent after kStaleUs; the ordered end only after end_ms AND held or at home
        const size_t s0=f.sent.size();f.run(4000,false);
        int raws=0;for(size_t i=s0;i<f.sent.size();++i)if(f.sent[i].rfind("COM:RAW",0)==0)++raws;
        check(raws<=11 && f.count("COM:STREAM STOP")==0,"E13 silence: frames stop within 100 ms ("+std::to_string(raws)+"), no end yet");
        f.v.sil=2;f.run(2000,false);check(f.count("COM:STREAM STOP")==0,"E14 walking home at end_ms: no end while walking");
        f.v.sil=3;f.run(10,false);check(f.count("COM:STREAM STOP 11 2")==1 && (f.r.state==S_STOP || f.r.state==S_IDLE),std::string("E15 at home after end_ms: the ordered end: ")+state_name(f.r.state)+" "+f.r.why+" "+f.last("COM:STREAM STOP"));
        f.v.sil=0;f.run(10,false);check(f.r.state==S_IDLE && !std::strcmp(f.r.last_end,"SILENCE") && f.r.ends_silence==1,"E16 back to idle");
        // data again: a new run
        f.run(300,true);check(f.r.state==S_RUN && f.r.runs==2,"E17 a second run");
        // end_ms 0: never ended by the runner
        f.r.end_ms_=0;f.v.sil=3;f.run(30000,false);check(f.count("COM:STREAM STOP")==1 && f.r.state==S_RUN,"E17b end_ms 0: the run is kept (waiting at home)");
    }
    {
        // TICK mode and the profile's tag
        Fake f;f.v.cue_mode=1;f.v.prof_bound=true;f.v.prof_game=7;f.run(400,true);
        const int r0=f.count("COM:RAWT ");f.run(1000,true);const int n=f.count("COM:RAWT ")-r0;
        const std::string last=f.last("COM:RAWT ");
        check(n>=199 && n<=201 && last.rfind("COM:RAWT 11 2 5000 ",0)==0 && last.size()>2 && last.substr(last.size()-2)==" 7","E18 TICK: 200/s, dt 5000, tag: "+last);
        Fake g;g.v.cue_hz=50;g.v.prof_bound=true;g.v.prof_game=3;g.run(400,true);
        const int g0=g.count("COM:RAW ");g.run(1000,true);
        const std::string gl=g.last("COM:RAW ");
        check(g.count("COM:RAW ")-g0>=49 && g.count("COM:RAW ")-g0<=51 && gl.rfind("COM:RAW 11 2 20 ",0)==0 && gl.substr(gl.size()-2)==" 3","E19 FRAME 50 Hz: interval 20, tag: "+gl);
    }
    {
        // a setup line refused: no ARM, cooldown; then tried again while data flows, every time (no lock, owner 2026-12-06)
        Fake f;f.refuse_prefix="COM:TUNE ";
        for(int t=0;t<300;++t)f.step(true);
        check(f.count("COM:ARM")==0 && f.r.state==S_COOL && !std::strcmp(f.r.last_end,"SETUP_REJECTED") && f.count("COM:TILT")==0,std::string("E20 a refused setup line: nothing after it, no arm, cooldown: ")+state_name(f.r.state));
        f.run(3500,true);
        check(f.r.state==S_COOL && f.count("COM:TUNE ")==2,std::string("E21 tried again after the cooldown: ")+state_name(f.r.state));
        f.run(20000,true);check(f.count("COM:TUNE ")>=7 && f.count("COM:ARM")==0,"E22 every 3 s while data flows, never armed past a refused line");
        f.refuse_prefix.clear();f.run(4000,true);check(f.r.state==S_RUN,"E23 once the line is taken: running");
    }
    {
        // the board ends the run itself: counted, cooldown, no restart for 3 s
        Fake f;f.run(400,true);check(f.r.state==S_RUN,"E24 run");
        f.v.phase=kPhFault;f.v.run_live=false;f.v.active=false;f.v.reason="LIVE_DIVERGENCE";f.run(5,true);
        check(f.r.state==S_COOL && f.r.ends_board==1 && !std::strcmp(f.r.last_end,"LIVE_DIVERGENCE"),"E25 board end: cooldown");
        f.v.phase=kPhOff;const size_t s0=f.sent.size();f.run(2900,true);check(f.sent.size()==s0,"E26 nothing within the cooldown");
        f.run(500,true);check(f.r.state==S_RUN && f.r.runs==2,"E27 after the cooldown a new run");
        // the sample lags the answer: a run whose phase still reads ARMED for a pass is not "ended by the board"
        Fake g;g.run(400,true);g.v.run_live=false;g.v.phase=kPhArmed;g.r.seen_live=false;g.r.t_state=g.v.now;g.run(100,true);
        check(g.r.state==S_RUN,"E27b a stale sample for 100 ms is not an end");
    }
    {
        // the app on the port: the run ends in order, nothing starts for 5 s
        Fake f;f.run(400,true);f.r.on_native(f.v.now);f.run(1,true);
        check(f.count("COM:STREAM STOP")==1 && f.r.state==S_STOP && f.r.ends_app==1,"E28 the app: ordered end");
        f.run(100,true);check(f.r.state==S_IDLE && !std::strcmp(f.r.why,"APP_CONNECTED"),"E29 idle, app connected");
        const size_t s0=f.sent.size();f.run(4800,true);check(f.sent.size()==s0,"E30 nothing while the app is there");
        f.run(500,true);check(f.r.state==S_RUN,"E31 after 5 s quiet: SimTools again");
        // COM:MODE native: the run ends in order, the runner is off
        f.mode=M_NATIVE;f.run(1,true);check(f.count("COM:STREAM STOP")==2 && f.r.state==S_OFF,"E32 native: ordered end, off");
        const size_t s1=f.sent.size();f.run(1000,true);check(f.sent.size()==s1,"E33 native: nothing");
        // the app arrives while the runner waits for ARMED: disarm, idle
        Fake g;g.arm_moves=false;for(int t=0;t<300 && g.r.state!=S_ARMWAIT;++t)g.step(true);
        check(g.r.state==S_ARMWAIT,"E33b waiting for ARMED");
        g.v.phase=kPhArmed;g.v.arm_id=5;g.r.on_native(g.v.now);g.pass();
        check(g.last("COM:DISARM")=="COM:DISARM 11 5" && g.r.state==S_IDLE,"E33c the app during the arm: disarmed");
    }
    {
        // ARM never reaches ARMED: timeout, no LIVE line; LIVE refused: DISARM
        Fake f;f.arm_moves=false;for(int t=0;t<4000 && f.r.state!=S_COOL;++t)f.step(true);
        check(f.count("COM:STREAM LIVE")==0 && !std::strcmp(f.r.last_end,"ARM_TIMEOUT"),std::string("E34 arm timeout: ")+f.r.last_end);
        Fake g;g.refuse_prefix="COM:STREAM LIVE ";for(int t=0;t<2000 && g.r.state!=S_COOL;++t)g.step(true);
        check(g.count("COM:DISARM 11 2")==1 && !std::strcmp(g.r.last_end,"LIVE_REJECTED"),std::string("E35 LIVE refused: disarm: ")+g.r.last_end);
        // the E-stop pressed during the setup lines: no arm
        Fake h;for(int t=0;t<300;++t){if(h.sent.size()==4)h.v.estop=true;h.step(true);}
        check(h.count("COM:ARM")==0 && !std::strcmp(h.r.last_end,"ESTOP"),std::string("E35b E-stop during setup: no arm: ")+h.r.last_end);
    }
    {
        // a stream must be a stream: one stray frame (or four) starts nothing
        Fake f;f.frame();f.run(200,false);check(f.sent.empty(),"E36 one frame starts nothing");
        Fake h;for(int i=0;i<4;++i){h.frame();h.pass();}h.run(300,false);check(h.sent.empty(),"E37 four frames start nothing");
        // the default recipe: $D filled with the board's own digest of what it holds at that moment
        Fake d;default_recipe(d.rec,10417);d.v.digest=[](uint32_t game)->uint32_t{return game==65000?0x1234abcdu:0;};d.run(400,true);
        check(d.count("COM:PROFILE 11 65000 1234abcd")==1 && d.r.state==S_RUN,"E39 default recipe: $D from the board, running");
        Fake e;default_recipe(e.rec,10417);e.run(400,true);check(e.count("COM:ARM")==0 && !std::strcmp(e.r.last_end,"NO_DIGEST"),"E40 no digest source: no arm");
        // silence with the defaults (end_ms 0): never ended by the runner, frames stop
        Fake h2;h2.r.end_ms_=0;h2.run(400,true);h2.v.sil=1;h2.run(60000,false);check(h2.r.state==S_RUN && h2.count("COM:STREAM STOP")==0,"E41 defaults: a minute of silence held, no end");
        // stale data (frames more than 100 ms old) starts nothing
        Fake g;for(int i=0;i<10;++i){g.frame();g.v.now+=200000;g.pass();}check(g.sent.empty(),"E38 a slow trickle (5 Hz) starts nothing");
    }
}
// ---------------- F: one byte stream, two readers (the board's console) ----------------
struct Console {
    // COBS reader exactly as CobsTransport.cpp cobs_read_process (512-byte buffer, overflow restarts) + the tap's restart.
    uint8_t acc[512];int pos=0;std::vector<std::string> cmds;int rxbad=0,ovf=0;
    Parser p;int frames=0;bool simtools=true;
    int tap(const uint8_t* b,int n){if(!simtools)return -1;int cut=-1;uint32_t v[6];for(int i=0;i<n;++i)if(p.feed(b[i],v)==1){++frames;cut=i;}return cut;}
    void read(const std::string& chunk) {
        const uint8_t* b=reinterpret_cast<const uint8_t*>(chunk.data());const int n=int(chunk.size());
        const int cut=tap(b,n);
        for(int i=0;i<n;++i) {
            if(b[i]==0) {
                if(pos>0){uint8_t d[600];int k=cobs_decode(acc,pos,d);
                    if(k<=0 && simtools && !cobs_rx_behind_junk(acc,pos,d,&k))k=-1;
                    if(k>0){if(d[0]==COBS_CH_CMD)cmds.push_back(std::string(reinterpret_cast<char*>(d+1),size_t(k-1)));}else ++rxbad;}
                pos=0;
            } else {if(pos<512)acc[pos++]=b[i]; else{pos=0;++ovf;}}
            if(i==cut)pos=0;
        }
    }
};
std::string cobs_cmd(const std::string& text,bool lead_zero) {
    std::string in;in.push_back(char(COBS_CH_CMD));in+=text;
    uint8_t out[600];const int n=cobs_encode(reinterpret_cast<const uint8_t*>(in.data()),int(in.size()),out);
    std::string f(reinterpret_cast<char*>(out),size_t(n));f.push_back('\0');
    return lead_zero?std::string(1,'\0')+f:f;
}
void test_console() {
    {
        Console c;std::string st;for(int i=0;i<300;++i)st+=std::to_string(i%4096)+",2048,2048,2048,2048,2048X";
        c.read(st);c.read("1,2,3");   // SimTools stopped in the middle of a frame
        c.read(cobs_cmd("COM:MODE native",false));
        check(c.frames==299 && c.cmds.size()==1 && c.cmds[0]=="COM:MODE native","F1 the app's first frame (no leading zero) decoded after SimTools traffic");
    }
    {
        Console c;std::string st;for(int i=0;i<300;++i)st+="2047,2048,2048,2048,2048,2048X";
        c.read(st);c.read(cobs_cmd("COM:MODE native",true));
        check(c.cmds.size()==1 && c.rxbad==0,"F2 with a leading zero as well");
    }
    {
        // a decimal SimTools stream of every value at every bit range never holds a zero byte: no COBS frame ever closes
        Console c;std::string st;for(int bits=8;bits<=16;++bits)for(uint32_t v=0;v<(1u<<bits);v+=(1u<<bits)/97+1)st+=std::to_string(v)+",0,"+std::to_string((1u<<bits)-1)+",1,2,3X\r\n";
        c.read(st);check(st.find('\0')==std::string::npos && c.cmds.empty() && c.rxbad==0,"F3 decimal SimTools data never closes a COBS frame");
    }
    {
        // binary output (a wrong SimTools setting) with zero bytes: frames dropped, no command, and the app still gets in
        Console c;std::string junk;uint32_t x=12345;for(int i=0;i<200000;++i){x=x*1103515245u+12345u;junk.push_back(char((x>>16)&0xff));}
        c.read(junk);
        int com=0;for(const auto& x:c.cmds)if(x.rfind("COM:",0)==0 || x.rfind("MCA",0)==0)++com;
        check(com==0,"F4 random binary bytes (with zeros) produce no COM: / MCA command ("+std::to_string(c.cmds.size())+" other frames, as in native mode)");
        c.read(cobs_cmd("COM:MODE?",true));check(!c.cmds.empty() && c.cmds.back()=="COM:MODE?","F5 the app gets in after binary junk (leading zero)");
    }
    {
        // native frames are never broken by the tap: commands that contain X, digits and commas
        Console c;c.read("X1,2,3,4,5,6X");
        const std::string t="COM:SIMTOOLS ADD COM:STREAM LIVE $T $A 1 10500 500000 3800 3800 0 50 0 63";
        c.read(cobs_cmd(t,false));c.read(cobs_cmd("COM:AXES?",false));c.read(cobs_cmd("COM:SIMTOOLS CFG 12 1 2 3 4 5 6 5000",false));
        check(c.cmds.size()==3 && c.cmds[0]==t && c.cmds[1]=="COM:AXES?","F6 native commands with X, digits, commas: intact");
        // and every chunking of the same bytes gives the same commands
        const std::string all=std::string("1,2,3,4,5,6X")+cobs_cmd(t,false)+"7,7,7,7,7,7X"+cobs_cmd("COM:MODE native",false);
        bool same=true;
        for(size_t k=1;k<=all.size();k+=7){Console d;d.read("X");for(size_t i=0;i<all.size();i+=k)d.read(all.substr(i,k));if(d.cmds.size()!=2 || d.cmds[0]!=t || d.cmds[1]!="COM:MODE native"){same=false;break;}}
        check(same,"F6b every chunk size: the same two commands");
    }
    {
        // native mode: the tap reads nothing (build 48 bit for bit): SimTools junk before a frame spoils that frame, as before
        Console c;c.simtools=false;c.read("2047,2048,2048,2048,2048,2048X");c.read(cobs_cmd("COM:MODE?",false));
        check(c.frames==0 && c.cmds.empty() && c.rxbad==1,"F7 native: the tap does nothing (the old reader's behaviour)");
        c.read(cobs_cmd("COM:MODE?",true));check(c.cmds.size()==1,"F8 native: a leading zero recovers, as always");
    }
}
}  // namespace

int main() {
    test_parser();
    test_values();
    test_recipe();
    test_settings();
    test_runner();
    test_console();
    std::printf("simtools49: %d checks, %d failed\n",checks,failures);
    return failures?1:0;
}
