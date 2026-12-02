#pragma once
// Build 43 (owner 2026-12-01): per-game cue profiles, checked and verified through a handshake.
// "Per game profiles loaded by app on and checked and verified through handshake, no way to bleed a dif game to wrong
// profile unit tested and integrate test on voron connected PCB"
//
// This header has no board dependency: the app compiles a byte copy of it (app/src/r14fw/R14Profile.h, sha pinned), so
// the canonical text and the digest are the same code on both sides. The board-side readback (the cue values the board
// actually holds -> Canon) is R14ProfileBoard.h.
//
// 1. Canon: the board-relevant content of a game profile, as integers in the units of the board's own query replies:
//      p   MCA preset index (0 off, 1 gentle, 2 moderate, 3 aggressive, 4 race_pro)                  MCA? / COM:CUE? id
//      c   COM:CUE gain_milli, lim_mpct, in_lp_mhz, hz                                               COM:CUE?
//      ag  COM:CUEAX gain_milli x6 (app order surge sway heave roll pitch yaw)                       COM:CUEAX?
//      al  COM:CUEAX lp_mhz x6 (-1 = follow COM:CUE's in_lp_mhz, 0 off)                              COM:CUEAX?
//      t   COM:TILT on, k_surge_milli, k_sway_milli, lp_mhz, rate_mdps, max_mdeg, hp_mhz, fs_fwd_mg,
//          fs_back_mg, fs_side_mg; tilt off: all ten 0                                               COM:TILT?
//      u   COM:TUNE rate, window, lp_mhz, q_milli, interp, div, slew_um_s, slew_urad_s, lead_us,
//          lead_tau_us, in_ms, out_ms, gap_ms, jump_um, jump_urad                                    COM:TUNE?
//      w   the washout IN FORCE (R14CueWash.h: the COM:CUEWASH override, else the preset's compiled table):
//          hp_mhz x6, lp_mhz x6, gain_milli x6, hp_q_milli x6, lp_q_milli x6                         COM:CUEWASH?
//      wt  the preset tilt terms in force: on, fc_mhz, q_milli, surge_gain_milli, sway_gain_milli     COM:CUEWASH?
// 2. Canonical text (format 1), one line, ASCII, fields separated by one space, integers in decimal, lists comma-separated:
//      P1 g=<game> p=<p> c=<4> ag=<6> al=<6> t=<10> u=<15> w=<30> wt=<5>
//    e.g. "P1 g=1 p=2 c=450,100000,0,100 ag=1000,1000,1000,1000,1000,1000 al=-1,-1,-1,-1,-1,-1 t=0,0,0,0,0,0,0,0,0,0
//          u=20000,10500,40000,707,1,8,0,0,0,0,3000,3000,100,50000,500000 w=800,800,1000,500,500,800,... wt=1,500,707,150,150"
//    (one line; the board prints it in two, PROFILE:CANON up to u= and PROFILE:CANONW from w=, joined by one space).
//    Build 44 (format 2): the cue mode (COM:CUEMODE, R14CueStage.h CueTune::mode / tick_hz) as   m=<mode>,<tick_hz>
//      mode 0 (per frame, the build 41 / 43 cue): the text is format 1 EXACTLY ("P1 ...", no m=), so every per-frame profile
//               keeps its build 43 digest and a build 43 board (which knows no mode) still matches it;
//      mode 1 (fixed tick): "P2 ..." with " m=1,<tick_hz>" appended after wt= (a build 43 board can never match it).
//      mode 2 (build 46, fixed tick with the play-out of every sample, COM:CUEMODE PLAY): " m=2,<tick_hz>" (a build 44/45 board
//               can never match it: it refuses COM:CUEMODE PLAY and holds mode 0 or 1).
// 3. Digest: 32-bit FNV-1a over the bytes of the canonical text (no terminator): h = 2166136261; for each byte b:
//    h ^= b; h *= 16777619 (mod 2^32). Printed as 8 lower-case hex digits. The game id is part of the text, so two games
//    with the same cue values still have different digests.
// 4. Game id: 16 bits, 1..65535 (0 = no game, never bound). The per-frame tag of a game frame is its game id.
//
// Binding (the board's side of the handshake; R14Commission.cpp runs it in the poll task):
//    COM:PROFILE <token> <game> <digest8hex>   binds the coming run (phase OFF only, nothing active, no stream open), with
//                                              the board's OWN digest of what it holds now (board) reported beside it
//    COM:PROFILE CLEAR                         ends a binding;   COM:PROFILE?  the binding, the board digest, the counters
//    A game stream (COM:STREAM LIVE / LIVE DRY with src 1, and a cued COM:RAW arm) starts only when bound, with the
//    binding's token, and the board digest NOW equal to the bound digest (stream_refusal). A frame (COM:RAW ... <tag>)
//    is cued only when its tag is the bound game (frame); any other is dropped and counted (rej), as missing data.
//    Cleared: boot (RAM only), COM:PROFILE CLEAR, a new bind, a change of a digested value after the bind
//    (CHANGED_AFTER_BIND), the run's end (RUN_END), a disarm / any return to phase OFF (DISARM), a fault (FAULT), a held
//    stop (HELD), a seek (SEEK).
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace r14 {
namespace profile {

constexpr int kFormat=2;   // build 44: format 2 = format 1 + the cue mode (m=, only when not per frame)
constexpr uint32_t kGameMin=1,kGameMax=65535;
enum { kTiltN=10, kTuneN=15, kWashN=30, kWashTiltN=5, kTextMax=1024 };

struct Canon {
    int32_t preset=0;
    int32_t gain_milli=0,lim_mpct=0,in_lp_mhz=0,hz=0;
    int32_t ax_gain_milli[6]={},ax_lp_mhz[6]={};
    int32_t tilt[kTiltN]={};     // on k_surge k_sway lp rate max hp fs_fwd fs_back fs_side (off: all 0)
    int32_t tune[kTuneN]={};     // the COM:TUNE? order
    int32_t wash[kWashN]={};     // COM:CUEWASH? in force: hp_mhz x6, lp_mhz x6, gain_milli x6, hp_q_milli x6, lp_q_milli x6
    int32_t wash_tilt[kWashTiltN]={};   // the preset tilt terms in force: on, fc_mhz, q_milli, surge_gain_milli, sway_gain_milli
    int32_t mode[2]={};          // build 44: cue mode (0 per frame, 1 fixed tick), tick_hz (0 when mode is 0)
    bool operator==(const Canon& o) const {return std::memcmp(this,&o,sizeof(Canon))==0;}
};
// Every field as one flat list (index order = the canonical text order after g=): 1+4+6+6+10+15+30+5 = 77 values of format 1,
// + 2 (build 44: mode, tick_hz) = 79.
enum { kFields1=77, kFields=79 };
inline int32_t* field_ptr(Canon& c,int i) {
    if(i==0)return &c.preset;
    if(i==1)return &c.gain_milli;
    if(i==2)return &c.lim_mpct;
    if(i==3)return &c.in_lp_mhz;
    if(i==4)return &c.hz;
    if(i<11)return &c.ax_gain_milli[i-5];
    if(i<17)return &c.ax_lp_mhz[i-11];
    if(i<27)return &c.tilt[i-17];
    if(i<42)return &c.tune[i-27];
    if(i<72)return &c.wash[i-42];
    if(i<kFields1)return &c.wash_tilt[i-72];
    if(i<kFields)return &c.mode[i-kFields1];
    return nullptr;
}
// The tilt list as the canon keeps it: off makes all ten 0 (the board's COM:TILT OFF holds TiltTune{} defaults that are
// not used while off; the canon must not depend on them).
inline void tilt_off(Canon& c){for(int i=0;i<kTiltN;++i)c.tilt[i]=0;}

inline bool game_ok(uint32_t g){return g>=kGameMin && g<=kGameMax;}

// The canonical text. Returns its length (< n), or -1 when it does not fit.
inline int text(uint32_t game,const Canon& c,char* out,size_t n) {
    if(!out || n<2)return -1;
    size_t at=0;
    auto put=[&](const char* s)->bool{const size_t k=std::strlen(s);if(at+k>=n)return false;std::memcpy(out+at,s,k);at+=k;out[at]=0;return true;};
    auto num=[&](long v)->bool{char b[16];std::snprintf(b,sizeof(b),"%ld",v);return put(b);};
    auto list=[&](const int32_t* v,int k)->bool{for(int i=0;i<k;++i){if(i && !put(","))return false;if(!num(long(v[i])))return false;}return true;};
    out[0]=0;
    const bool m2=c.mode[0]!=0;   // build 44: format 2 only for a mode other than per frame
    bool ok=put(m2?"P2 g=":"P1 g=") && num(long(game)) && put(" p=") && num(long(c.preset)) && put(" c=");
    const int32_t cue[4]={c.gain_milli,c.lim_mpct,c.in_lp_mhz,c.hz};
    ok=ok && list(cue,4) && put(" ag=") && list(c.ax_gain_milli,6) && put(" al=") && list(c.ax_lp_mhz,6) &&
       put(" t=") && list(c.tilt,kTiltN) && put(" u=") && list(c.tune,kTuneN) &&
       put(" w=") && list(c.wash,kWashN) && put(" wt=") && list(c.wash_tilt,kWashTiltN);
    if(m2)ok=ok && put(" m=") && list(c.mode,2);
    return ok?int(at):-1;
}
inline uint32_t fnv1a32(const char* s,size_t n) {
    uint32_t h=2166136261u;
    for(size_t i=0;i<n;++i){h^=uint8_t(s[i]);h*=16777619u;}
    return h;
}
// 0 only when the text does not fit (never for values in the int32 range: 42 fields of at most 11 characters).
inline uint32_t digest(uint32_t game,const Canon& c) {
    char t[kTextMax+128];const int n=text(game,c,t,sizeof(t));
    return n<0?0u:fnv1a32(t,size_t(n));
}
inline void hex8(uint32_t d,char out[9]){std::snprintf(out,9,"%08lx",(unsigned long)d);}

// "COM:PROFILE <token> <game> <digest>" after "COM:PROFILE ": token 1..2^32-1, game 1..65535, digest exactly 8 hex
// digits (either case). Nothing else on the line. False: refused (COM:ERR).
inline bool parse_bind(const char* q,uint32_t& token,uint32_t& game,uint32_t& dig) {
    auto skip=[&](){while(*q==' ')++q;};
    auto dec=[&](uint32_t& v)->bool{
        skip();if(*q<'0' || *q>'9')return false;
        unsigned long long n=0;int k=0;
        while(*q>='0' && *q<='9'){n=n*10+unsigned(*q-'0');++q;if(++k>10)return false;}
        if(n>0xffffffffull || (*q && *q!=' '))return false;
        v=uint32_t(n);return true;};
    if(!dec(token) || !token || !dec(game) || !game_ok(game))return false;
    skip();
    uint32_t d=0;int k=0;
    for(;k<8;++k) {
        const char ch=q[k];int v=-1;
        if(ch>='0' && ch<='9')v=ch-'0';else if(ch>='a' && ch<='f')v=ch-'a'+10;else if(ch>='A' && ch<='F')v=ch-'A'+10;
        if(v<0)return false;
        d=(d<<4)|uint32_t(v);
    }
    q+=8;
    if(*q && *q!=' ')return false;
    skip();if(*q)return false;
    dig=d;return true;
}
// The optional tag of COM:RAW (its 11th field). false: not a valid tag (the frame is refused, COM:ERR). 0 never valid:
// a tag that wrapped past 65535 to 0, or a 0 sent for "no game", is refused, not taken as untagged.
inline bool tag_ok(uint32_t t){return game_ok(t);}

// The board's binding and its counters (poll task only, except reads for the replies).
struct Binding {
    bool bound=false;
    uint32_t token=0,game=0,digest=0;    // what COM:PROFILE bound (digest: the app's)
    uint32_t board_at_bind=0;            // the board's own digest when it was bound
    const char* cleared="BOOT";          // why there is no binding now (NONE while bound)
    uint32_t binds=0,clears=0;
    uint32_t frames=0;                   // tagged frames of the bound game taken since the bind
    uint32_t rej=0;                      // frames dropped by the profile rule since boot (every reason below)
    uint32_t rej_untagged=0,rej_wrong=0,rej_unbound=0;
    uint32_t refusals=0;                 // game streams refused since boot
    const char* last_refusal="NONE";
    uint32_t last_wrong_tag=0;
    void bind(uint32_t tk,uint32_t g,uint32_t d,uint32_t board_now) {
        if(bound)clears++;
        bound=true;token=tk;game=g;digest=d;board_at_bind=board_now;cleared="NONE";binds++;frames=0;
    }
    void clear(const char* why) {
        if(!bound)return;
        bound=false;cleared=why;clears++;
    }
    bool match_now(uint32_t board_now) const {return bound && digest==board_now;}
    // nullptr: a game stream may start; else its refusal name.
    const char* stream_refusal(uint32_t tk,uint32_t board_now) const {
        if(!bound)return "PROFILE_NOT_BOUND";
        if(tk!=token)return "PROFILE_TOKEN";
        if(board_now!=digest)return "PROFILE_MISMATCH";
        return nullptr;
    }
    const char* refuse(const char* why){refusals++;last_refusal=why;return why;}
    // One game frame (tag 0 = the frame carried none): true = cue it.
    bool frame(uint32_t tag) {
        if(!bound){rej++;rej_unbound++;return false;}
        if(!tag){rej++;rej_untagged++;return false;}
        if(tag!=game){rej++;rej_wrong++;last_wrong_tag=tag;return false;}
        frames++;return true;
    }
};

}  // namespace profile
}  // namespace r14

// Build 43: the board's capability in COM:BUILD? (after the homing tag; the homing tag itself is not touched).
constexpr const char* kR14ProfileTag=" profile=1";
// Build 43, host tests only (as r14_commission_home_gate): the profile rule on (the board's boot state) or off for the
// scenarios that predate it. Nothing on the board calls it.
void r14_commission_profile_gate(bool on);
