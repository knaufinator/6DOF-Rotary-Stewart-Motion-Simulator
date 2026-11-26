// Build 35: COM:CUEAX, the per-axis input settings of the cue stage (CueAxes in R14CueStage.h):
// the command parser and the settings store. Pure logic, shared with the host tests and the PC sim;
// the store is two calls the caller gives (as R14RateLimit.h), so a mock store tests it on a PC.
//
//   COM:CUEAX <axis> <gain_milli> <lp_mhz>   axis 0..5 or surge sway heave roll pitch yaw (app order);
//                                            gain 0..2000; lp -1 = follow COM:CUE, 0 = off, 500..20000
//   COM:CUEAX RESET                          every axis back to unset (gain 1000, lp -1): build 33b
//   COM:CUEAX SAVE                           the values in force to the store; loaded at every boot
//   COM:CUEAX?                               values in force, effective corners, what the store holds
//
// Store: NVS namespace "stewart" (the settings of the commissioning profile), keys cueax0..cueax5,
// one int32 per axis = gain_milli * 65536 + (lp_mhz + 1), and cueax_ok, written 0 first and 1 last,
// so a save cut short leaves a store the boot does not take (it then runs unset: build 33b).
#pragma once
#include "R14CueStage.h"
#include <cstdint>
#include <cstring>
namespace r14 {
namespace cueax {
static constexpr const char* kAxisNames[6]={"surge","sway","heave","roll","pitch","yaw"};
static constexpr const char* kOkKey="cueax_ok";
inline const char* key(int i){static const char* const k[6]={"cueax0","cueax1","cueax2","cueax3","cueax4","cueax5"};return i>=0 && i<6?k[i]:nullptr;}
inline int32_t pack(int32_t gain_milli,int32_t lp_mhz){return gain_milli*65536+(lp_mhz+1);}
inline bool unpack(int32_t v,int32_t& gain_milli,int32_t& lp_mhz) {
    if(v<0)return false;
    gain_milli=v>>16;lp_mhz=(v&0xffff)-1;
    return CueAxes::gain_ok(gain_milli) && CueAxes::lp_ok(lp_mhz);
}
// One space-separated token: an axis index or name. -1 when it is neither.
inline int axis_of(const char*& q) {
    while(*q==' ')++q;
    const char* e=q;while(*e && *e!=' ')++e;
    const size_t n=size_t(e-q);
    int a=-1;
    if(n==1 && *q>='0' && *q<='5')a=*q-'0';
    for(int i=0;i<6 && a<0;++i)if(n==std::strlen(kAxisNames[i]) && !std::strncmp(q,kAxisNames[i],n))a=i;
    if(a>=0)q=e;
    return a;
}
// A decimal integer token (optional '-'), at most 9 digits; q moves past it.
inline bool int_of(const char*& q,int32_t& v) {
    while(*q==' ')++q;
    bool neg=false;if(*q=='-'){neg=true;++q;}
    if(*q<'0' || *q>'9')return false;
    int64_t x=0;int d=0;
    while(*q>='0' && *q<='9'){x=x*10+(*q-'0');++q;if(++d>9)return false;}
    if(*q && *q!=' ')return false;
    v=int32_t(neg?-x:x);return true;
}
inline bool at_end(const char* q){while(*q==' ')++q;return *q==0;}
// What follows "COM:CUEAX ": an axis set. false: not a set line, or out of bounds.
inline bool parse_set(const char* q,int& axis,int32_t& gain_milli,int32_t& lp_mhz) {
    axis=axis_of(q);
    return axis>=0 && int_of(q,gain_milli) && int_of(q,lp_mhz) && at_end(q) &&
           CueAxes::gain_ok(gain_milli) && CueAxes::lp_ok(lp_mhz);
}
enum Stored : int { NONE=0, OK=1, BAD=2 };
inline const char* stored_name(int s){return s==OK?"ok":s==BAD?"bad":"none";}
using Get=bool(*)(const char* key,int32_t* value);
using Set=bool(*)(const char* key,int32_t value);
// Boot: read the store once. Only a complete store (cueax_ok 1, six keys in range) is taken;
// anything else leaves a at unset (build 33b) and says BAD (NONE: no cueax_ok at all).
inline int load(Get get,CueAxes& a) {
    a=CueAxes{};
    int32_t ok=0;
    if(!get || !get(kOkKey,&ok))return NONE;
    if(ok!=1)return BAD;
    CueAxes r;
    for(int i=0;i<6;++i){int32_t v=0;if(!get(key(i),&v) || !unpack(v,r.gain_milli[i],r.lp_mhz[i]))return BAD;}
    a=r;return OK;
}
inline bool save(Set set,const CueAxes& a) {
    if(!set || !a.valid() || !set(kOkKey,0))return false;
    for(int i=0;i<6;++i)if(!set(key(i),pack(a.gain_milli[i],a.lp_mhz[i])))return false;
    return set(kOkKey,1);
}
}
}
