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
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
static long long checks=0;
static void require(bool v,const std::string& why){++checks;if(!v)throw std::runtime_error(why);}

static float spd(float gear) {
    StewartConfig c;initDefaultStewartConfig(&c);c.virtual_gear=gear;computeStepsPerDegree(&c);return c.steps_per_degree;
}
int main() {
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
