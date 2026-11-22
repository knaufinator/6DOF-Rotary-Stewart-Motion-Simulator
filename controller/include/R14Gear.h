// Build 30: the drive's electronic gear (AASD-15A Pn098/Pn102) as a setting of the firmware.
//
// One pulse moves the motor `gear` encoder counts (2500 lines x 4 = 10000 a motor turn, 50:1
// planetary: 500 000 encoder counts a turn of the arm = 1388.889 a degree). So
//   gear 2 (Pn098=2/Pn102=1, every build up to 29): 694.444 pulses a degree of the arm;
//   gear 1 (Pn098=1/Pn102=1):                       1388.889 pulses a degree of the arm.
// The firmware cannot read the drive's Pn: the owner sets them at the drive and tells the board
// (COM:GEAR n, stored; COM:GEAR CONFIRM n for this boot). The single source of the scale is
// stewartConfig.virtual_gear (NVS "drv_gear", the IK's steps_per_degree, DRIVE:?); this header
// holds the copy the R14 code reads (slot()), set wherever that scale is set.
//
// Every position bound of the stream path was proven at gear 2 in pulses: c2 pulses there are the
// arm angle c2 / 694.444 deg = 2 * c2 encoder counts. At(c2, g) is that same angle in pulses at
// gear g: c2 at gear 2 (bit for bit the number of build 29), 2 * c2 at gear 1. The rate, ramp,
// window-of-time (w20, acc, w100) and per-block bounds stay in pulses at both gears: they are what
// the engine and the drive's input filter see (drive proof 2 was in pulses), so at gear 1 the same
// numbers are half the arm speed. Raising them for gear 1 needs a MEASURED proof at 1:1 first.
//
// Arming: at gear 2 with nothing confirmed the board is build 29 (no new step for the operator).
// Any other stored gear arms only after the owner has confirmed that same gear this boot; a
// confirmation that differs from the stored gear refuses every arm and every stream.
// PC tested: tests/test_r14_gear.cpp; the plant scenario gear_cmd.
#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
namespace r14gear {
constexpr int kDefault=2;           // build 29 and before; the boot value with nothing stored
constexpr int kMin=1,kMax=2;
constexpr int32_t kEncPerArmTurn=500000;   // 2500 x 4 x 50
inline constexpr bool valid(int g){return g>=kMin && g<=kMax;}
// A bound proven at gear 2 (c2 pulses) as pulses at gear g: the same arm angle.
inline constexpr int32_t at(int32_t c2,int g){return g==1?c2*2:c2;}
static_assert(at(41000,2)==41000 && at(41000,1)==82000,"gear 2 is build 29 bit for bit; gear 1 is the same angle");
static_assert(at(41000,1)<INT32_MAX/1000,"gear 1 counts stay far inside 32-bit arithmetic");
// Pulses a degree of the arm at gear g (float, for display and tools; the IK has its own).
inline constexpr double pulses_per_deg(int g){return double(kEncPerArmTurn)/(360.0*double(g));}
// The gear of a steps_per_degree (stewart-core computeStepsPerDegree), 0 when it is neither.
inline int from_steps_per_degree(float spd) {
    if(!std::isfinite(spd))return 0;
    if(std::fabs(spd-694.44445f)<0.01f)return 2;
    if(std::fabs(spd-1388.8889f)<0.02f)return 1;
    return 0;
}
// The stored gear in force (0 = the drive scale is neither 1 nor 2: nothing arms).
inline std::atomic<int>& slot(){static std::atomic<int> g{kDefault};return g;}
// The owner's confirmation for this boot (RAM only; 0 = none).
inline std::atomic<int>& confirmed(){static std::atomic<int> c{0};return c;}
inline int now(){return slot().load(std::memory_order_relaxed);}
// A gear-2 bound at the gear in force (gear 2 when the slot is not valid: the smaller bound; nothing
// arms then anyway).
inline int32_t scaled(int32_t c2){const int g=now();return at(c2,valid(g)?g:kDefault);}
// Why an arm or a stream start is refused for the gear, or nullptr.
inline const char* arm_refusal(int gear,int conf) {
    if(!valid(gear))return "GEAR_INVALID";
    if(conf==0)return gear==kDefault?nullptr:"GEAR_UNCONFIRMED";
    return conf==gear?nullptr:"GEAR_MISMATCH";
}
inline const char* arm_refusal(){return arm_refusal(now(),confirmed().load(std::memory_order_relaxed));}
}
// Build 31: the arm travel limit as a setting in degrees from home (owner msgs 84, 87, 88: "+-60
// degrees from home ... as parameters that we can adjust later"). Kept in milli-degrees (integers
// only), set over the link (COM:LIMIT <deg>, only disarmed and still, stored in the settings store
// as "arm_lim_md"), clamped to 1..60 degrees, default 60. Every position bound of the stream path
// (stream ceiling, counter bound, LIVE limit, the engine-0 walk-home window, the COM:LT / COM:LT6
// target bound) is this angle in pulses at the gear in force:
//   counts(md, g) = floor(md * 500000 / (360000 * g))
//   60 deg:    41666 at gear 2, 83333 at gear 1 (the owner's numbers, msg 85)
//   59.04 deg: 41000 at gear 2, 82000 at gear 1 (build 29 / 30 bit for bit: host tests set 59.04)
// The compile-time ceiling every static size and 32-bit check is made for is kStaticMax (gear 1 at
// 60 deg, rounded up): nothing the board takes passes it.
namespace r14limit {
constexpr int32_t kMinMilli=1000,kMaxMilli=60000,kDefaultMilli=60000;
constexpr int32_t kBuild29Milli=59040;     // the 41000 of builds 27-30 at gear 2
constexpr int32_t kStaticMax=83334;        // gear 1 at 60 degrees: 83333.3 rounded up
inline constexpr int32_t clamp(int32_t md){return md<kMinMilli?kMinMilli:(md>kMaxMilli?kMaxMilli:md);}
inline constexpr bool in_range(int32_t md){return md>=kMinMilli && md<=kMaxMilli;}
inline constexpr int32_t counts(int32_t md,int g){return int32_t(int64_t(md)*r14gear::kEncPerArmTurn/(int64_t(360000)*(g==1?1:2)));}
static_assert(counts(60000,2)==41666 && counts(60000,1)==83333,"the owner's 60 degrees (msg 85)");
static_assert(counts(kBuild29Milli,2)==41000 && counts(kBuild29Milli,1)==82000,"59.04 degrees is build 29 / 30");
static_assert(counts(kMaxMilli,1)<kStaticMax && counts(kMinMilli,2)==694,"the static ceiling holds every setting");
static_assert(int64_t(kStaticMax)*1000<INT32_MAX && int64_t(kStaticMax)*12000<INT32_MAX,"32-bit arithmetic at the static ceiling");
// The setting in force (milli-degrees; boot: the stored value when in range, else the default).
inline std::atomic<int32_t>& slot(){static std::atomic<int32_t> m{kDefaultMilli};return m;}
inline int32_t milli(){return slot().load(std::memory_order_relaxed);}
// The limit in pulses at the gear in force (gear 2 when the gear slot is not valid: the smaller).
inline int32_t now_counts(){const int g=r14gear::now();return counts(milli(),r14gear::valid(g)?g:r14gear::kDefault);}
// A bound proven at gear 2 (c2 pulses) at the gear in force, and never past the travel limit.
inline int32_t within(int32_t c2){const int32_t s=r14gear::scaled(c2),l=now_counts();return s<l?s:l;}
// "60.000" from 60000 (no float formatting on the poll task).
inline void text(int32_t md,char out[12]){
    if(md<0)md=0;
    const int32_t f=md%1000;int i=0;char t[8];int n=0;int32_t v=md/1000;
    do{t[n++]=char('0'+v%10);v/=10;}while(v && n<7);
    while(n)out[i++]=t[--n];
    out[i++]='.';out[i++]=char('0'+f/100);out[i++]=char('0'+(f/10)%10);out[i++]=char('0'+f%10);out[i]=0;
}
// "60", "59.04", "45.5": degrees with up to 3 whole digits and 3 decimals into milli-degrees; false
// on anything else (a sign, an exponent, more digits). The caller clamps to 1..60 and says so.
inline bool parse(const char*& q,int32_t& md){
    while(*q==' ')++q;
    int32_t w=0,f=0;int nd=0,fd=0;
    while(*q>='0' && *q<='9'){if(++nd>3)return false;w=w*10+(*q-'0');++q;}
    if(*q=='.'){++q;while(*q>='0' && *q<='9'){if(++fd>3)return false;f=f*10+(*q-'0');++q;}}
    if(!nd && !fd)return false;
    if(*q && *q!=' ')return false;
    for(int i=fd;i<3;++i)f*=10;
    md=w*1000+f;return true;
}
}
