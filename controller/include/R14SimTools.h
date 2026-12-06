#pragma once
// Build 49 (owner 2026-12-06): SimTools mode. "Be able to put the firmware into a SimTools mode ... in the app, just say native
// format versus SimTools ... some kind of standard interface that SimTools can interact with ... fully compatible and not really
// reliant on the application thereafter." Pure logic, no SDK call: the console task of the board (R14Commission.cpp
// r14_simtools_rx / r14_simtools_poll) and the host tests run the same code. Design: C:\6dof\reports\simtools-mode-design-20261206.md,
// user guide docs\SIMTOOLS_MODE.md.
//
// THE WIRE (the published standard, the 2020 firmware's own string, so a 2020 SimTools setup carries over):
//   SimTools "Interface - Output":  <Axis1a>,<Axis2a>,<Axis3a>,<Axis4a>,<Axis5a>,<Axis6a>X
//   Output Type Decimal, Output Bit Range 12 (0..4095; 8..16 settable on the board), any baud (USB CDC: the baud is not used),
//   Output Rate 10 ms (1..20 ms work: the board resamples at its own cue rate). No startup / shutdown string needed.
//   Axis1..Axis6 = the 2020 firmware's x, y, z, Ry, Rx, Rz (Controller.ino 61d0859, helpers.cpp getAlpha; the 2020 tester
//   Form1.cs): x forward (surge), y to the left (sway, + = left), z up (heave), Ry pitch (+ = nose down), Rx roll (+ = left side
//   up), Rz yaw (+ = nose left). The default stored map (kMap2020) turns them into the board's surge sway heave roll pitch yaw
//   with the board's signs (sway + = right, pitch + = nose up). Owner 2026-12-06: "same as old". SimTools never commands an arm:
//   the board's pose stage, governor, travel window and kinematics turn the values into arm positions.
//   SimTools mode is UNFILTERED on the board (owner: "board cue off for SIMtools, rely on SIMtools filtering"): the default run
//   settings (default_recipe) have no washout preset, no tilt, no input or pose low-pass; every limit stays.
//
// THE MODE (NVS st_mode, COM:MODE native|simtools; a blank board, and every board that never stored it: native = build 48 bit for bit):
//   native    nothing here runs; every byte goes to the COBS reader as before.
//   simtools  every received byte goes to BOTH readers. The SimTools parser takes only printable decimal frames ending in 'X'; the
//             COBS reader takes only zero-terminated frames (a decimal SimTools stream never holds a 0x00 byte, so it can never close
//             a COBS frame), and its buffer is restarted after every valid SimTools frame (so junk before the app's first frame
//             cannot spoil it). A native command from the port suspends the runner for kNativeQuietUs (the app is back in).
//
// THE RUNNER (the board's own "app" for SimTools, no PC needed): data flowing + homed + at rest + the stored rig setup in order ->
//   the stored recipe (the native setup lines the app chose, COM:CUE / COM:TUNE / COM:GOV / ... / COM:PROFILE bind) line by line
//   through the normal command path, each waited for its COM:ACCEPT; COM:ARM; COM:STREAM LIVE (the recipe's last line); then one
//   COM:RAW (FRAME mode, at the cue rate) or COM:RAWT (TICK / PLAY mode) per period with the newest SimTools sample while the data
//   is fresh. Silence (owner: "should just mimic data always, SIMtools will home after runs anyway"): the board HOLDS the last pose
//   and stays armed; data again is followed (the pose stage's rejoin, the governor limits the catch-up). Two stored options, both
//   OFF (0) by default: walk_ms (st_walk_ms: the run's walk home on silence, as COM:HOMEAFTER does in native mode) and end_ms
//   (st_end_ms: the ordered end, COM:STREAM STOP, once held or at home). A run the board ended itself (a limit, divergence, a fault)
//   waits kCooldownUs and starts again while data arrives; conditions that need a person (E-stop, drive alarm, lost home) refuse a
//   start until cleared and re-homed, as in native mode.
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <cstdlib>

namespace r14st {

using SettingGet=bool(*)(const char*,int32_t*);
using SettingSet=bool(*)(const char*,int32_t);

enum Mode : int { M_NATIVE=0, M_SIMTOOLS=1 };
inline const char* mode_name(int m){return m==M_SIMTOOLS?"simtools":"native";}
inline int mode_of(const char* s){return !std::strcmp(s,"native")?M_NATIVE:!std::strcmp(s,"simtools")?M_SIMTOOLS:-1;}

// ---- Settings (NVS) ----
constexpr const char* kKeyMode="st_mode";     // 0 native (default), 1 simtools
constexpr const char* kKeyBits="st_bits";     // SimTools Output Bit Range, 8..16 (default 12)
constexpr const char* kKeyMap="st_map";       // packed axis map (pack_map)
constexpr const char* kKeyEnd="st_end_ms";    // silence end of a run, ms: 0 never (default), 1000..600000
constexpr const char* kKeyWalk="st_walk_ms";  // the run's walk home on silence, ms: 0 never (default), 500..600000
constexpr const char* kKeyRLen="st_rlen";     // the recipe blob's length
constexpr const char* kKeyRSum="st_rsum";     // and its FNV-1a sum (a cut-short write is no recipe)
constexpr const char* kKeyRecipe="st_recipe"; // the recipe (blob)
constexpr int kBitsMin=8,kBitsMax=16,kBitsDefault=12;
constexpr int32_t kEndMinMs=1000,kEndMaxMs=600000,kEndDefaultMs=0;
constexpr int32_t kWalkMinMs=500,kWalkMaxMs=600000,kWalkDefaultMs=0;
// The 2020 firmware's order and signs (see the header comment): board surge = +Axis1, sway = -Axis2, heave = +Axis3,
// roll = +Axis5, pitch = -Axis4, yaw = +Axis6.
constexpr int8_t kMap2020[6]={1,-2,3,5,-4,6};
struct Settings {
    int mode=M_NATIVE;
    int bits=kBitsDefault;
    // map[j]: the SimTools axis (1..6, negative = inverted) that feeds board axis j (surge sway heave roll pitch yaw).
    int8_t map[6]={kMap2020[0],kMap2020[1],kMap2020[2],kMap2020[3],kMap2020[4],kMap2020[5]};
    int32_t end_ms=kEndDefaultMs;
    int32_t walk_ms=kWalkDefaultMs;
    static bool end_ok(int32_t v){return v==0 || (v>=kEndMinMs && v<=kEndMaxMs);}
    static bool walk_ok(int32_t v){return v==0 || (v>=kWalkMinMs && v<=kWalkMaxMs);}
    bool map_ok() const {
        int seen=0;
        for(int j=0;j<6;++j){const int a=map[j]<0?-map[j]:map[j];if(a<1 || a>6 || ((seen>>a)&1))return false;seen|=1<<a;}
        return true;
    }
    bool valid() const {return (mode==M_NATIVE || mode==M_SIMTOOLS) && bits>=kBitsMin && bits<=kBitsMax && end_ok(end_ms) && walk_ok(walk_ms) && map_ok();}
};
// 4 bits per board axis: bit 3 = inverted, bits 0..2 = SimTools axis 1..6.
inline int32_t pack_map(const int8_t m[6]){int32_t v=0;for(int j=0;j<6;++j){const int a=m[j]<0?-m[j]:m[j];v|=int32_t((a&7)|(m[j]<0?8:0))<<(4*j);}return v;}
inline void unpack_map(int32_t v,int8_t m[6]){for(int j=0;j<6;++j){const int n=(v>>(4*j))&15;const int a=n&7;m[j]=int8_t((n&8)?-a:a);}}
enum Stored : int { ST_NONE=0, ST_OK=1, ST_BAD=2 };
// Nothing stored: the defaults (native). A value out of range: the defaults (ST_BAD), so a cut-short store never leaves a board
// in SimTools mode by accident.
inline int load(SettingGet get,Settings& out) {
    out=Settings{};
    if(!get)return ST_NONE;
    Settings s;int32_t v=0;bool any=false;
    if(get(kKeyMode,&v)){s.mode=int(v);any=true;}
    if(get(kKeyBits,&v)){s.bits=int(v);any=true;}
    if(get(kKeyMap,&v)){unpack_map(v,s.map);any=true;}
    if(get(kKeyEnd,&v)){s.end_ms=v;any=true;}
    if(get(kKeyWalk,&v)){s.walk_ms=v;any=true;}
    if(!any)return ST_NONE;
    if(!s.valid())return ST_BAD;
    out=s;return ST_OK;
}
// The configuration (bits, map, end) first, the mode last: a store cut short before the mode keeps the mode it had.
inline bool save_cfg(SettingSet set,const Settings& s){return set && s.valid() && set(kKeyBits,s.bits) && set(kKeyMap,pack_map(s.map)) && set(kKeyEnd,s.end_ms) && set(kKeyWalk,s.walk_ms);}
inline bool save_mode(SettingSet set,int mode){return set && (mode==M_NATIVE || mode==M_SIMTOOLS) && set(kKeyMode,mode);}

// ---- The SimTools frame parser ----
// Grammar (bytes): [spaces CR LF TAB ignored anywhere]  d{1,6} ',' d{1,6} ',' d{1,6} ',' d{1,6} ',' d{1,6} ',' d{1,6} 'X'
// Starts in DISCARD: everything up to the first 'X' is dropped (the board cannot know where a stream it joined began). Any other
// byte (a letter, a 0x00, a binary value, a seventh field, an empty field, a seventh digit) makes the frame bad: it is dropped and
// the parser waits for the next 'X'. A frame is never partly used.
struct Parser {
    enum { DISCARD=0, COLLECT=1 };
    int st=DISCARD,field=0,digits=0;
    uint32_t cur[6]={};
    uint32_t frames=0,bad=0,resyncs=0;
    void reset(){st=DISCARD;field=0;digits=0;}
    static bool blank(uint8_t b){return b==' ' || b=='\r' || b=='\n' || b=='\t';}
    // 1: a whole frame is in out[6]; 0: nothing yet; -1: a frame was dropped.
    int feed(uint8_t b,uint32_t out[6]) {
        if(st==DISCARD) {
            if(b=='X'){st=COLLECT;field=0;digits=0;cur[0]=0;++resyncs;}
            return 0;
        }
        if(blank(b))return 0;
        if(b>='0' && b<='9') {
            if(digits>=6){++bad;st=DISCARD;return -1;}
            cur[field]=cur[field]*10u+uint32_t(b-'0');++digits;return 0;
        }
        if(b==',') {
            if(!digits || field>=5){++bad;st=DISCARD;return -1;}
            ++field;digits=0;cur[field]=0;return 0;
        }
        if(b=='X') {
            const bool ok=digits && field==5;
            field=0;digits=0;   // an 'X' always starts the next frame
            if(!ok){++bad;cur[0]=0;return -1;}
            for(int i=0;i<6;++i)out[i]=cur[i];
            cur[0]=0;++frames;return 1;
        }
        ++bad;st=DISCARD;return -1;
    }
};

// ---- Values ----
// SimTools value v (0 .. 2^bits - 1) to milli-percent of the axis' full scale (COM:RAW's unit), -100000 .. +100000; 50 % = 0.
// Values above the range are clamped (counted by the caller), never trusted.
inline int32_t milli_pct(uint32_t v,int bits,bool* clamped=nullptr) {
    const uint32_t mx=(uint32_t(1)<<bits)-1u;
    if(v>mx){v=mx;if(clamped)*clamped=true;}
    const int64_t num=(int64_t(2)*int64_t(v)-int64_t(mx))*100000;
    int64_t r=num>=0?(num+int64_t(mx)/2)/int64_t(mx):-((-num+int64_t(mx)/2)/int64_t(mx));
    if(r>100000)r=100000;
    if(r<-100000)r=-100000;
    return int32_t(r);
}
// Six SimTools values to the six board axes (surge sway heave roll pitch yaw) through the map. Returns how many were clamped.
inline int map_frame(const uint32_t in[6],const Settings& s,int32_t out[6]) {
    int n=0;
    for(int j=0;j<6;++j) {
        const int a=s.map[j]<0?-s.map[j]:s.map[j];
        bool c=false;const int32_t v=milli_pct(in[a-1],s.bits,&c);
        if(c)++n;
        out[j]=s.map[j]<0?-v:v;
    }
    return n;
}

// ---- The recipe: the native setup lines of a SimTools run, chosen and stored by the app ----
// One line per row ('\n'), printable ASCII, at most kLineMax characters, at most kLinesMax rows, kRecipeMax bytes in all. $T stands
// for the token of the board's reference, $A for the arm id; nothing else may hold a '$'. Allowed: the setup verbs of a game run
// (each a request the poll task answers COM:ACCEPT / COM:REJECT kind=<k>) and, as the LAST line, exactly one
// "COM:STREAM LIVE $T $A <src limit vmax w20 acc w100 stale max_s axes ...>" (never DRY). Not allowed: anything that references,
// homes, stores, moves or changes the rig (COM:REF, COM:SEEK*, COM:LIMIT, COM:GEAR, COM:HOMECAL, COM:CUEAX SAVE, COM:AUTOHOME ...).
constexpr int kLineMax=200,kLinesMax=24,kRecipeMax=1536;
// The request kind the board answers a line with; 0: not allowed in a recipe.
inline int line_kind(const char* l) {
    auto pre=[&](const char* p){return !std::strncmp(l,p,std::strlen(p));};
    if(pre("COM:STREAM LIVE $T $A ") && !pre("COM:STREAM LIVE $T $A DRY"))return 23;
    if(pre("MCA:preset:"))return 12;
    if(pre("COM:CUE "))return 12;
    if(pre("COM:CUEAX ") && !pre("COM:CUEAX SAVE"))return 12;
    if(pre("COM:CUEWASH "))return 12;
    if(pre("COM:CUEMODE "))return 12;
    if(pre("COM:TILT "))return 12;
    if(pre("COM:TUNE "))return 7;
    if(pre("COM:GOV on "))return 29;
    if(pre("COM:LIVECFG "))return 29;
    if(pre("COM:LIVE6CFG css "))return 29;
    if(pre("COM:PADSEL "))return 19;
    if(pre("COM:PROFILE $T "))return 43;
    return 0;
}
inline uint32_t fnv1a(const char* p,int n){uint32_t h=2166136261u;for(int i=0;i<n;++i){h^=uint8_t(p[i]);h*=16777619u;}return h;}
struct Recipe {
    char text[kRecipeMax+1]={};
    int len=0;
    int lines=0;
    int start[kLinesMax]={},size[kLinesMax]={};
    bool ok=false;
    const char* why="EMPTY";
    int bad_line=-1;
    void clear(){text[0]=0;len=0;lines=0;ok=false;why="EMPTY";bad_line=-1;}
    // Append one row (staging; validate() judges the whole).
    bool add(const char* l) {
        const int n=int(std::strlen(l));
        if(lines>=kLinesMax || n<1 || n>kLineMax || len+n+(len?1:0)>kRecipeMax)return false;
        if(len)text[len++]='\n';
        std::memcpy(text+len,l,size_t(n));len+=n;text[len]=0;
        return index();
    }
    bool set(const char* p,int n) {
        clear();
        if(n<0 || n>kRecipeMax)return false;
        std::memcpy(text,p,size_t(n));text[n]=0;len=n;
        return index();
    }
    bool index() {
        lines=0;ok=false;why="EMPTY";
        if(!len)return true;
        int s=0;
        for(int i=0;i<=len;++i) {
            if(i==len || text[i]=='\n') {
                if(lines>=kLinesMax){why="TOO_MANY_LINES";return false;}
                start[lines]=s;size[lines]=i-s;++lines;s=i+1;
            }
        }
        return true;
    }
    // The line i as a C string (copied, at most kLineMax).
    void line(int i,char* out) const {const int n=size[i]>kLineMax?kLineMax:size[i];std::memcpy(out,text+start[i],size_t(n));out[n]=0;}
    // The whole recipe judged; ok and why set. nullptr = usable.
    const char* validate() {
        ok=false;bad_line=-1;
        if(!len || !lines){why="EMPTY";return why;}
        int live=-1;
        for(int i=0;i<lines;++i) {
            char l[kLineMax+1];
            if(size[i]<1 || size[i]>kLineMax){bad_line=i;why="LINE_LENGTH";return why;}
            line(i,l);
            for(int k=0;l[k];++k){const uint8_t c=uint8_t(l[k]);if(c<0x20 || c>0x7e){bad_line=i;why="NOT_PRINTABLE";return why;}}
            const int kind=line_kind(l);
            if(!kind){bad_line=i;why="VERB_NOT_ALLOWED";return why;}
            // '$' only as $T (and $A in the LIVE line), each a word of its own.
            for(int k=0;l[k];++k) {
                if(l[k]!='$')continue;
                const char t=l[k+1];
                if(!(t=='T' || (t=='A' && kind==23) || (t=='D' && kind==43)) || (l[k+2] && l[k+2]!=' ') || k==0 || l[k-1]!=' '){bad_line=i;why="PLACEHOLDER";return why;}
            }
            if(kind==23){if(live>=0){bad_line=i;why="TWO_LIVE_LINES";return why;}live=i;}
        }
        if(live<0){why="NO_LIVE_LINE";return why;}
        if(live!=lines-1){bad_line=live;why="LIVE_NOT_LAST";return why;}
        ok=true;why="NONE";return nullptr;
    }
    uint32_t sum() const {return fnv1a(text,len);}
};
// Line i with $T / $A / $D filled in ($D: the board's own profile digest, 8 hex digits). false: it does not fit.
inline bool fill(const char* l,uint32_t token,uint32_t arm,char* out,size_t cap,uint32_t digest=0) {
    size_t w=0;
    for(int k=0;l[k];++k) {
        if(l[k]=='$' && (l[k+1]=='T' || l[k+1]=='A' || l[k+1]=='D')) {
            char num[12];const int n=l[k+1]=='D'?std::snprintf(num,sizeof(num),"%08lx",(unsigned long)digest):
                                 std::snprintf(num,sizeof(num),"%lu",(unsigned long)(l[k+1]=='T'?token:arm));
            if(n<0 || w+size_t(n)>=cap)return false;
            std::memcpy(out+w,num,size_t(n));w+=size_t(n);++k;continue;
        }
        if(w+1>=cap)return false;
        out[w++]=l[k];
    }
    out[w]=0;return true;
}

// The default SimTools run settings (owner 2026-12-06: the board adds no cueing and no smoothing; every limit stays):
//   MCA:preset:off                      no washout (also drops any COM:CUEWASH override)
//   COM:CUE 1000 100000 0 100           gain 1.0, the soft limit at 100 % of the axis scale (a limit, not a filter: linear to
//                                       80 %, then a tanh knee to 100 %), no input low-pass, 100 frames a second
//   COM:TUNE 20000 <win> 0 707 0 8 0 0 0 0 1000 3000 100 50000 500000
//                                       pose low-pass OFF, no interpolation (the newest pose held), no slew, no lead,
//                                       ease in / out 3 s (as native), the stream gap 100 ms, jump limits wide; window = lane limit
//   COM:TILT OFF / COM:CUEAX RESET      no tilt coordination, no per-axis gain or low-pass
//   COM:CUEMODE FRAME                   one cue step per frame (the runner sends at 100 Hz)
//   COM:GOV on 1 use 800 rise 25 tau 30 groups 110222 edge 500 vmax <vmax>   the pose governor (speed / accel budget)
//   COM:PADSEL 1                        the pulse-count check of the lanes (as every native game run)
//   COM:PROFILE $T <game> $D            the run's binding to what the board holds (its own digest)
//   COM:STREAM LIVE $T $A 1 <limit> <vmax> <w20> <acc> 0 50 0 63   six lanes, the lane limit, speed / step / accel caps, no time cap
// limit: the lane travel limit in pulses (the caller: the stored travel limit and kDefaultWindowDeg at the gear in force, the
// smaller); vmax, w20, acc: the "gentle" rig-ready caps (62 deg/s at gear 2). The app may store its own recipe instead.
constexpr uint32_t kSimToolsGame=65000;
constexpr int32_t kDefaultWindowDeg=15,kDefaultVmax=86000,kDefaultW20=1720,kDefaultAcc=3800;
inline bool default_recipe(Recipe& r,int32_t limit,int32_t vmax=kDefaultVmax,int32_t w20=kDefaultW20,int32_t acc=kDefaultAcc,uint32_t game=kSimToolsGame) {
    r.clear();
    const int32_t win=limit<10500?limit:10500;   // PoseTune::kWindowMax
    char t[kLineMax+1],g[kLineMax+1],p[kLineMax+1],lv[kLineMax+1];
    std::snprintf(t,sizeof(t),"COM:TUNE 20000 %ld 0 707 0 8 0 0 0 0 3000 3000 100 50000 500000",(long)win);
    std::snprintf(g,sizeof(g),"COM:GOV on 1 use 800 rise 25 tau 30 groups 110222 edge 500 vmax %ld",(long)vmax);
    std::snprintf(p,sizeof(p),"COM:PROFILE $T %lu $D",(unsigned long)game);
    std::snprintf(lv,sizeof(lv),"COM:STREAM LIVE $T $A 1 %ld %ld %ld %ld 0 50 0 63",(long)limit,(long)vmax,(long)w20,(long)acc);
    const char* const l[]={"MCA:preset:off","COM:CUE 1000 100000 0 100",t,"COM:TILT OFF","COM:CUEAX RESET","COM:CUEMODE FRAME",g,"COM:PADSEL 1",p,lv};
    for(const char* x:l)if(!r.add(x))return false;
    return r.validate()==nullptr;
}

// ---- The runner ----
// Phases of the board as the runner needs them (R14CommissionModel.h Phase).
constexpr int kPhOff=0,kPhArmed=4,kPhFault=6,kPhHeld=9,kPhStream=11;
constexpr uint64_t kStaleUs=100000;          // a sample older than this is not sent again (silence starts)
constexpr int kFlowFrames=5;                 // a run starts only on a stream: 5 valid frames ...
constexpr uint64_t kFlowWindowUs=500000;     // ... within 500 ms, the newest fresh
constexpr uint64_t kReplyUs=1000000;         // a setup line's ACCEPT / REJECT
constexpr uint64_t kArmUs=3000000;           // COM:ARM to ARMED (the supervisor wait is 300 ms)
constexpr uint64_t kStopUs=60000000;         // the ordered end's walk home (the board's own budget is far below)
constexpr uint64_t kNativeQuietUs=5000000;   // a native command suspends the runner this long
constexpr uint64_t kCooldownUs=3000000;      // after a run the board ended, or a start that failed
constexpr uint32_t kTickPeriodUs=5000;
constexpr uint64_t kSampleGraceUs=200000;    // the board's sample may lag an answer by a pass       // TICK / PLAY runs: one COM:RAWT per 5 ms (dt_us 5000 >= PLAY's 2000)

struct View {
    uint64_t now=0;
    int phase=kPhOff;            // the model's phase
    bool active=false;           // the model is not at rest (arming, a run, a seek ...)
    bool referenced=false;
    uint8_t homed=0;             // homed since boot / the last power event, bit per axis
    uint32_t token=0,arm_id=0;
    bool run_live=false;         // phase STREAM with a LIVE run (any stage)
    int sil=0;                   // R14PoseStage.h Silence of the run in hand (0 none, 1 HOLD, 2 WALKING_HOME, 3 WAITING_HOME)
    bool estop=false;
    uint8_t alarms=0;            // drive alarm lines (0x3f = drives off)
    bool ah_busy=false;          // the board's own automatic homing runs
    bool engine_busy=false;      // the stream engine still has the pads (the walk home of an ended run, a probe)
    const char* setup=nullptr;   // the stored rig setup's refusal (glue): nullptr = in order
    const char* reason="NONE";   // the model's reason (named when the board ended a run)
    int cue_mode=0;              // 0 FRAME, 1 TICK, 2 PLAY (after the recipe)
    int cue_hz=100;              // FRAME rate
    bool prof_bound=false;uint32_t prof_game=0;
    uint32_t (*digest)(uint32_t game)=nullptr;   // the board's own profile digest of what it holds now ($D)
};
// The poll task's answers to requests, newest last: the glue keeps them, the runner asks for the first answer of a kind after seq.
struct Answer { uint32_t seq=0; int kind=0; bool accepted=false; };
using AnswerOf=bool(*)(int kind,uint32_t after,bool* accepted);

enum State : int { S_OFF=0, S_IDLE, S_SETUP, S_ARM, S_ARMWAIT, S_OPEN, S_RUN, S_STOP, S_COOL };
inline const char* state_name(int s) {
    static const char* const n[]={"OFF","IDLE","SETUP","ARM","ARMWAIT","OPEN","RUN","STOP","COOL"};
    return s>=S_OFF && s<=S_COOL?n[s]:"?";
}
struct Runner {
    int state=S_OFF;
    const char* why="NATIVE";
    // Intake (console task): the newest mapped sample, the arrival times of the last kFlowFrames.
    int32_t sample[6]={};
    uint64_t t_frame[kFlowFrames]={};int n_frame=0;uint64_t last_frame=0;
    uint32_t frames=0,clamped=0,sent=0,emitted_dup=0;
    // Native traffic (the app is on the port).
    uint64_t native_at=0;bool native_seen=false;uint32_t natives=0;
    // The run in hand.
    int line_i=0;uint32_t wait_seq=0;int wait_kind=0;uint64_t t_state=0;
    uint32_t token=0,arm=0,n=0;uint64_t next_emit=0;int run_mode=0;int run_hz=100;uint32_t tag=0;
    const char* last_end="NONE";
    uint32_t runs=0,ends_board=0,ends_silence=0,ends_app=0,fails=0;
    bool stop_sent=false,seen_live=false;const char* stop_why="NONE";
    char line[256]={};          // the line the glue sends this pass (empty: none)
    uint32_t seq_now=0;         // the newest answer seq the glue had when the runner sent (snapshot)

    // ---- intake ----
    void on_frame(uint64_t now,const int32_t v[6],int nclamped) {
        std::memcpy(sample,v,sizeof(sample));
        for(int i=kFlowFrames-1;i>0;--i)t_frame[i]=t_frame[i-1];
        t_frame[0]=now;if(n_frame<kFlowFrames)++n_frame;
        last_frame=now;++frames;clamped+=uint32_t(nclamped);
    }
    void on_native(uint64_t now){native_at=now;native_seen=true;++natives;}
    bool fresh(uint64_t now) const {return n_frame>0 && now>=last_frame && now-last_frame<=kStaleUs;}
    bool flowing(uint64_t now) const {return n_frame>=kFlowFrames && fresh(now) && now-t_frame[kFlowFrames-1]<=kFlowWindowUs;}
    bool silent_for(uint64_t now,uint64_t us) const {return !n_frame || (now>=last_frame && now-last_frame>=us);}
    bool app_present(uint64_t now) const {return native_seen && now>=native_at && now-native_at<kNativeQuietUs;}

    // ---- helpers ----
    void to(int s,uint64_t now,const char* w=nullptr){state=s;t_state=now;if(w)why=w;}
    void say(const char* l){std::snprintf(line,sizeof(line),"%s",l);}
    void expect(int kind,uint32_t seq){wait_kind=kind;wait_seq=seq;}
    // A start that failed, or a run the board ended: the cooldown, then a new start while data arrives (owner 2026-12-06: no lock).
    void count_end(uint64_t now){to(S_COOL,now);}
    // Why a run cannot start now (nullptr: it can). Only asked with data flowing.
    const char* start_refusal(const View& v) const {
        if(v.setup)return v.setup;
        if(v.estop)return "ESTOP";
        if((v.alarms&0x3f)==0x3f)return "DRIVES_OFF";
        if(v.alarms&0x3f)return "DRIVE_ALARM";
        if(v.ah_busy)return "AUTOHOME_BUSY";
        if((v.homed&0x3f)!=0x3f || !v.referenced)return "NEEDS_HOME";
        if(v.phase!=kPhOff || v.active || v.engine_busy)return "NOT_AT_REST";
        return nullptr;
    }

    // ---- one pass (console task). mode: the board's mode; ans: the answers; seq: the newest answer seq now.
    // On return line[] holds the command the glue sends now (empty: none). At most one per pass.
    void pass(int mode,const View& v,AnswerOf ans,uint32_t seq) {
        line[0]=0;
        const uint64_t now=v.now;
        if(mode!=M_SIMTOOLS) {
            // Switched to native with a run of ours open: end it in order once, then off.
            if(state==S_RUN && v.run_live && !stop_sent){say_stop();stop_why="NATIVE_MODE";++ends_app;}
            if(state!=S_OFF){state=S_OFF;why="NATIVE";}
            return;
        }
        if(state==S_OFF){to(S_IDLE,now,"NO_DATA");}
        // The app is on the port: a run of ours ends in order (the app takes over), nothing starts.
        if(app_present(now)) {
            switch(state) {
            case S_RUN:
                if(v.run_live && !stop_sent){say_stop();stop_why="APP";++ends_app;to(S_STOP,now,"APP_CONNECTED");return;}
                break;
            case S_ARMWAIT:
                if(v.phase==kPhArmed){disarm(v.arm_id);to(S_IDLE,now,"APP_CONNECTED");return;}
                break;
            case S_IDLE: case S_SETUP:
                to(S_IDLE,now,"APP_CONNECTED");return;
            case S_COOL:
                return;   // the app on the port does not shorten a cooldown
            default:break;   // S_ARM / S_OPEN wait for their answer; S_STOP for the end
            }
        }
        switch(state) {
        case S_IDLE: {
            if(!flowing(now)){why="NO_DATA";return;}
            if(const char* r=start_refusal(v)){why=r;return;}
            line_i=0;token=v.token;stop_sent=false;
            to(S_SETUP,now,"STARTING");
            setup_next(v,ans,seq);
            return;
        }
        case S_SETUP: setup_next(v,ans,seq);return;
        case S_ARM: {
            bool acc=false;
            if(ans(2,wait_seq,&acc)) {
                if(!acc){fail(now,"ARM_REJECTED");return;}
                to(S_ARMWAIT,now);return;
            }
            if(now-t_state>kReplyUs)fail(now,"ARM_NO_REPLY");
            return;
        }
        case S_ARMWAIT:
            // The sample may be a pass older than the answer: OFF counts only after kSampleGraceUs.
            if(v.phase==kPhArmed){arm=v.arm_id;open_run(v,seq);return;}
            if(v.phase==kPhFault || (v.phase==kPhOff && now-t_state>kSampleGraceUs) || now-t_state>kArmUs)fail(now,v.phase==kPhFault?"ARM_FAULT":"ARM_TIMEOUT");
            return;
        case S_OPEN: {
            bool acc=false;
            if(ans(23,wait_seq,&acc)) {
                if(!acc){if(v.phase==kPhArmed)disarm(arm);fail(now,"LIVE_REJECTED");return;}
                run_mode=v.cue_mode;run_hz=v.cue_hz==50 || v.cue_hz==100 || v.cue_hz==125 || v.cue_hz==200?v.cue_hz:100;tag=v.prof_bound?v.prof_game:0;
                n=0;next_emit=now;++runs;seen_live=false;
                to(S_RUN,now,"RUNNING");return;
            }
            if(now-t_state>kReplyUs){if(v.phase==kPhArmed)disarm(arm);fail(now,"LIVE_NO_REPLY");}
            return;
        }
        case S_RUN: {
            if(v.run_live)seen_live=true;
            if(!v.run_live && (seen_live || now-t_state>kSampleGraceUs)) {
                // The board ended the run itself (a fault, a held stop, the E-stop in stop mode, a drive alarm, a lost home, a
                // CUE_CLIP / LIVE_DIVERGENCE end). Never restarted at once: kCooldownUs, then again while data arrives.
                ++ends_board;last_end=v.reason;why="RUN_ENDED_BY_BOARD";count_end(now);return;
            }
            if(fresh(now)){emit(v);return;}
            // Silence: the board holds the last pose, armed (walk_ms 0, the default) or walks home after walk_ms. end_ms (0 = never,
            // the default) after the last sample, held or at home: the ordered end (it walks home from a HOLD, disarms at home).
            why="SILENCE";
            if(end_ms_>0 && silent_for(now,uint64_t(end_ms_)*1000) && (v.sil==1 || v.sil==3) && !stop_sent) {
                say_stop();stop_why="SILENCE";++ends_silence;to(S_STOP,now,"ENDING");
            }
            return;
        }
        case S_STOP:
            if(v.phase==kPhOff && !v.run_live && !v.engine_busy){last_end=stop_why;to(S_IDLE,now,"NO_DATA");stop_sent=false;return;}
            if(v.phase==kPhFault || v.phase==kPhHeld){++ends_board;last_end=v.reason;count_end(now);stop_sent=false;return;}
            if(now-t_state>kStopUs){last_end="STOP_TIMEOUT";count_end(now);stop_sent=false;}
            return;
        case S_COOL:
            why="COOLDOWN";
            if(now-t_state>=kCooldownUs){to(S_IDLE,now,"NO_DATA");}
            return;
        default:return;
        }
    }
    int32_t end_ms_=kEndDefaultMs;
    const Recipe* recipe=nullptr;
private:
    void disarm(uint32_t id){std::snprintf(line,sizeof(line),"COM:DISARM %lu %lu",(unsigned long)token,(unsigned long)id);}
    void say_stop(){char l[64];std::snprintf(l,sizeof(l),"COM:STREAM STOP %lu %lu",(unsigned long)token,(unsigned long)arm);say(l);stop_sent=true;}
    void fail(uint64_t now,const char* w){++fails;last_end=w;why=w;count_end(now);}
    void setup_next(const View& v,AnswerOf ans,uint32_t seq) {
        const uint64_t now=v.now;
        if(!recipe || !recipe->ok){fail(now,"NO_RECIPE");return;}
        if(line_i>0) {   // the answer to the line sent last
            bool acc=false;
            if(!ans(wait_kind,wait_seq,&acc)){if(now-t_state>kReplyUs)fail(now,"SETUP_NO_REPLY");return;}
            if(!acc){fail(now,"SETUP_REJECTED");return;}
        }
        // The rig may have changed while the lines went out (E-stop, alarm, homing lost): stop before arming.
        if(const char* r=start_refusal(v)){fail(now,r);return;}
        if(line_i<recipe->lines-1) {
            char raw[kLineMax+1];recipe->line(line_i,raw);
            const int kind=line_kind(raw);
            uint32_t dig=0;
            if(kind==43 && std::strstr(raw,"$D")){if(!v.digest){fail(now,"NO_DIGEST");return;}dig=v.digest(uint32_t(std::strtoul(raw+15,nullptr,10)));}
            if(!fill(raw,token,0,line,sizeof(line),dig)){fail(now,"LINE_TOO_LONG");line[0]=0;return;}
            expect(kind,seq);++line_i;t_state=now;return;
        }
        // The setup is in: arm.
        char l[64];std::snprintf(l,sizeof(l),"COM:ARM %lu",(unsigned long)token);say(l);
        expect(2,seq);to(S_ARM,now);
    }
    void open_run(const View& v,uint32_t seq) {
        char raw[kLineMax+1];recipe->line(recipe->lines-1,raw);
        if(!fill(raw,token,arm,line,sizeof(line))){line[0]=0;fail(v.now,"LINE_TOO_LONG");return;}
        expect(23,seq);to(S_OPEN,v.now);
    }
    void emit(const View& v) {
        const uint64_t now=v.now;
        const uint64_t period=run_mode==0?uint64_t(1000000/run_hz):kTickPeriodUs;
        if(now<next_emit)return;
        next_emit+=period;
        if(next_emit<=now)next_emit=now+period;   // behind (a slow pass): no burst to catch up
        ++n;
        const int32_t* s=sample;
        if(run_mode==0) {
            const unsigned ms=unsigned(1000/run_hz);
            if(tag)std::snprintf(line,sizeof(line),"COM:RAW %lu %lu %u %lu %ld %ld %ld %ld %ld %ld %lu",(unsigned long)token,(unsigned long)arm,ms,(unsigned long)n,
                                 (long)s[0],(long)s[1],(long)s[2],(long)s[3],(long)s[4],(long)s[5],(unsigned long)tag);
            else std::snprintf(line,sizeof(line),"COM:RAW %lu %lu %u %lu %ld %ld %ld %ld %ld %ld",(unsigned long)token,(unsigned long)arm,ms,(unsigned long)n,
                               (long)s[0],(long)s[1],(long)s[2],(long)s[3],(long)s[4],(long)s[5]);
        } else {
            if(tag)std::snprintf(line,sizeof(line),"COM:RAWT %lu %lu %lu %lu %ld %ld %ld %ld %ld %ld %lu",(unsigned long)token,(unsigned long)arm,(unsigned long)kTickPeriodUs,
                                 (unsigned long)n,(long)s[0],(long)s[1],(long)s[2],(long)s[3],(long)s[4],(long)s[5],(unsigned long)tag);
            else std::snprintf(line,sizeof(line),"COM:RAWT %lu %lu %lu %lu %ld %ld %ld %ld %ld %ld",(unsigned long)token,(unsigned long)arm,(unsigned long)kTickPeriodUs,
                               (unsigned long)n,(long)s[0],(long)s[1],(long)s[2],(long)s[3],(long)s[4],(long)s[5]);
        }
        ++sent;
    }
};

// COM:MODE? / COM:SIMTOOLS? capability: the app looks for this in the MODE: reply (COM:BUILD? is left byte for byte as build 48).
constexpr int kSimToolsVersion=1;

}  // namespace r14st
