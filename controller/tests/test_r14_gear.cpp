// PC tests of build 30: the drive gear (R14Gear.h).
//   - at(c2, g): gear 2 is every build-29 number bit for bit; gear 1 is twice it (the same arm angle);
//   - the gear of a steps_per_degree computed by stewart-core's own computeStepsPerDegree (the IK's
//     scale) at gear 1 and 2, and none for the pre-R13 80 or nonsense;
//   - the arm rule: gear 2 with nothing confirmed arms (build 29); gear 1 only confirmed 1; a
//     confirmation that differs refuses; an invalid gear never arms;
//   - pulses per degree, and the angles of the bounds at both gears;
//   - 32-bit headroom of the gear-1 numbers in the products the stream path forms.
#include "R14Gear.h"
#include "R14StreamM0Model.h"
#include "InverseKinematics.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
static long long checks=0;
static void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}

// Build 31: the arm travel limit (r14limit): counts at both gears, the clamp, the text, the parser, and
// every bound of the stream path made from it (59.04 is build 29 / 30; 60 the owner's default).
static void limits() {
    using namespace r14limit;
    require(kDefaultMilli==60000 && kMinMilli==1000 && kMaxMilli==60000 && kStaticMax==83334,"the limit's constants");
    require(counts(60000,2)==41666 && counts(60000,1)==83333 && counts(59040,2)==41000 && counts(59040,1)==82000,"60 and 59.04 degrees");
    require(counts(1000,2)==694 && counts(1000,1)==1388 && counts(45000,2)==31250 && counts(45000,1)==62500 && counts(20000,2)==13888,"1, 45 and 20 degrees");
    for(int32_t md=kMinMilli;md<=kMaxMilli;md+=7) {
        const int32_t c2=counts(md,2),c1=counts(md,1);
        require(c1==2*c2 || c1==2*c2+1,"gear 1 is twice gear 2 (floor) at "+std::to_string(md));
        require(double(c2)<=double(md)/1000.0*694.4445 && double(c2)>double(md)/1000.0*694.4444-1.0,"gear-2 counts are the angle at "+std::to_string(md));
        require(c1<kStaticMax,"inside the static ceiling");
    }
    require(clamp(0)==1000 && clamp(999)==1000 && clamp(60001)==60000 && clamp(75000)==60000 && clamp(45500)==45500,"the clamp");
    require(in_range(1000) && in_range(60000) && !in_range(999) && !in_range(60001) && !in_range(-5),"in range");
    char t[12];
    text(60000,t);require(std::string(t)=="60.000","text 60");
    text(59040,t);require(std::string(t)=="59.040","text 59.04");
    text(1000,t);require(std::string(t)=="1.000","text 1");
    text(45505,t);require(std::string(t)=="45.505","text 45.505");
    struct P {const char* in;bool ok;int32_t md;};
    for(const P& c:{P{"60",true,60000},P{"59.04",true,59040},P{"45.5",true,45500},P{"0.5",true,500},P{".5",true,500},P{"7.",true,7000},
                    P{"60.000",true,60000},P{"75",true,75000},P{"123",true,123000},P{"1234",false,0},P{"60.0001",false,0},P{"-5",false,0},
                    P{"+5",false,0},P{"5e1",false,0},P{"",false,0},P{".",false,0},P{"5x",false,0},P{"5 ",true,5000}}) {
        const char* q=c.in;int32_t md=-1;const bool ok=parse(q,md);
        require(ok==c.ok && (!ok || md==c.md),std::string("parse '")+c.in+"'");
    }
    const int g0=r14gear::now();const int32_t l0=milli();
    for(int g:{2,1}) for(int32_t md:{60000,59040,45000,10000,1000}) {
        r14gear::slot().store(g);slot().store(md);
        const int32_t c=counts(md,g);
        require(now_counts()==c && r14m0::ceiling_now()==c && r14m0::live_max_now()==c && r14m0::counter_now()==c && r14m0::limit_max()==c,"the bounds are the limit");
        require(r14m0::default_now()==std::min(r14gear::at(13888,g),c),"the default never past the limit");
        require(r14m0::div_default_now()==r14gear::at(2000,g) && r14m0::div_max_now()==r14gear::at(21000,g),"the divergence bounds stay the gear's");
        require(within(10500)==std::min(r14gear::at(10500,g),c),"within()");
    }
    r14gear::slot().store(0);slot().store(60000);require(now_counts()==41666,"an invalid gear: gear 2's (the smaller) count");
    r14gear::slot().store(g0);slot().store(l0);
    require(r14m0::live_max_now()==41000 && r14m0::default_now()==13888,"59.04 at gear 2: build 29 bit for bit");
    // The products of the stream path at the static ceiling (gear 1, 60 degrees).
    require(int64_t(kStaticMax)*2<INT32_MAX && int64_t(kStaticMax)*1000<INT32_MAX,"2 x 83334 and 83334 x 1000 fit in 32 bits");
}
static float spd(float gear) {
    StewartConfig c;initDefaultStewartConfig(&c);c.virtual_gear=gear;computeStepsPerDegree(&c);return c.steps_per_degree;
}
int main() {
    // Build 31: build 29's bounds are the travel limit at 59.04 degrees; limits() below checks the setting.
    r14limit::slot().store(r14limit::kBuild29Milli);
    try {
        // Every gear-2 number of build 29 is itself at gear 2, twice at gear 1.
        const int32_t build29[]={41000,13888,10500,7000,2000,21000,500,350,30000,1};
        for(int32_t c:build29) {
            require(r14gear::at(c,2)==c,"gear 2 changes "+std::to_string(c));
            require(r14gear::at(c,1)==2*c,"gear 1 of "+std::to_string(c));
        }
        // The IK's scale (stewart-core) at the two gears and its gear.
        require(std::fabs(spd(2.0f)-694.4444f)<0.001f && r14gear::from_steps_per_degree(spd(2.0f))==2,"gear 2 scale");
        require(std::fabs(spd(1.0f)-1388.8889f)<0.002f && r14gear::from_steps_per_degree(spd(1.0f))==1,"gear 1 scale");
        require(r14gear::from_steps_per_degree(spd(80.0f))==0 && r14gear::from_steps_per_degree(spd(4.0f))==0 && r14gear::from_steps_per_degree(NAN)==0,"other scales");
        require(r14gear::from_steps_per_degree(694.44445f)==2,"the literal of build 29's ready()");
        // Pulses per degree; the bounds as arm angles are the same at both gears.
        require(std::fabs(r14gear::pulses_per_deg(2)-694.4444444)<1e-6 && std::fabs(r14gear::pulses_per_deg(1)-1388.8888889)<1e-6,"pulses per degree");
        for(int32_t c:{41000,10500,13888,21000}) {
            const double d2=c/r14gear::pulses_per_deg(2),d1=r14gear::at(c,1)/r14gear::pulses_per_deg(1);
            require(std::fabs(d1-d2)<1e-9,"angle of "+std::to_string(c)+" differs between gears");
        }
        require(std::fabs(41000/r14gear::pulses_per_deg(2)-59.04)<1e-9,"41000 is 59.04 degrees");
        require(std::lround(59.0*r14gear::pulses_per_deg(1))==81944 && std::lround(60.0*r14gear::pulses_per_deg(1))==83333,"59 and 60 degrees at gear 1");
        // The arm rule.
        using r14gear::arm_refusal;
        auto w=[](const char* s){return std::string(s?s:"");};
        require(w(arm_refusal(2,0))=="","gear 2, nothing confirmed: build 29");
        require(w(arm_refusal(2,2))=="","gear 2 confirmed 2");
        require(w(arm_refusal(2,1))=="GEAR_MISMATCH","gear 2 confirmed 1");
        require(w(arm_refusal(1,0))=="GEAR_UNCONFIRMED","gear 1 unconfirmed");
        require(w(arm_refusal(1,1))=="","gear 1 confirmed 1");
        require(w(arm_refusal(1,2))=="GEAR_MISMATCH","gear 1 confirmed 2");
        require(w(arm_refusal(0,0))=="GEAR_INVALID" && w(arm_refusal(3,3))=="GEAR_INVALID" && w(arm_refusal(0,2))=="GEAR_INVALID","invalid gears");
        // The slot and scaled().
        require(r14gear::now()==2 && r14gear::confirmed().load()==0,"boot values");
        r14gear::slot().store(1);require(r14gear::scaled(41000)==82000 && r14m0::live_max_now()==82000,"scaled at gear 1");
        r14gear::slot().store(0);require(r14gear::scaled(41000)==41000,"invalid gear: the smaller bound");
        r14gear::slot().store(2);require(r14gear::scaled(41000)==41000 && r14m0::live_max_now()==41000,"scaled at gear 2");
        // 32-bit headroom at gear 1: the largest products of the stream path with counts at 82000.
        const int64_t far=r14gear::at(r14m0::kLimitCeiling,1);
        require(2*far<INT32_MAX && far*1000<INT32_MAX,"2 x 82000 and 82000 x 1000 fit in 32 bits");
        require(int64_t(far)*100<INT32_MAX,"the home deadline |linked| x 100 us fits");
        limits();
        // IK at gear 1: the same angle gives twice the counts, to within the rounding of one count.
        {
            StewartConfig c2,c1;initDefaultStewartConfig(&c2);initDefaultStewartConfig(&c1);
            c2.virtual_gear=2;c1.virtual_gear=1;computeStepsPerDegree(&c2);computeStepsPerDegree(&c1);
            for(double deg:{0.5,10.0,30.0,59.0,59.04}) {
                const long n2=std::lround(deg*c2.steps_per_degree),n1=std::lround(deg*c1.steps_per_degree);
                require(std::labs(n1-2*n2)<=1,"IK counts at "+std::to_string(deg)+" deg: "+std::to_string(n1)+" vs 2 x "+std::to_string(n2));
            }
        }
    } catch(const std::exception& x) {std::printf("FAIL: %s\n",x.what());return 1;}
    std::printf("r14 gear: %lld checks passed\n",checks);
    return 0;
}
