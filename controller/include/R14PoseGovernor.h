#pragma once
// R14PoseGovernor: a pose-coherent speed and travel governor between the pose stage and the IK.
// Owner msgs 111/113/115 (2026-11-23): 500k pps is the upper limit, no hard stop, do not slow the rider,
// "if we are at the edge of what we can do, just do a portion of it". Design and simulation:
// C:\6dof-soak\six-motor\gov\DESIGN.md.
//
// Each stage evaluation (div x 500 us) it takes the pose the stage asks for (req) and gives the IK a pose
// (out) that moves from the pose it gave last time (q) by a per-axis fraction of the wanted increment:
//   d_j   = (req_j - req_prev_j) + return_j            the request's own motion plus a slow return of what
//                                                      was given up before (e = req_prev - q, time constant
//                                                      ret_tau); d_j never has the opposite sign of the
//                                                      request's motion (never the wrong way); while the
//                                                      request is still, the return alone moves, capped
//   out_j = q_j + s_g(j) * d_j                         s_g in [0, 1], one fraction per priority group
// The fractions are the largest, in give-up order (group 0 first: heave; then group 1: surge, sway; group 2:
// roll, pitch, yaw last), such that every leg's planned step J_k . (s * d) stays inside
//   |step| <= use * vmax * dt                          the lane's peak rate (500k pps: 250 per block)
//   |c_k + step| <= travel                             the leg's travel about the reference (limit - edge)
// with J the IK Jacobian at q (pulses per mm / per rad, closed form below, no extra IK call). A fraction
// falls as far as it must in one evaluation and rises at most `rise` per second (no step back up).
// The lanes (LiveShaper) and the divergence ceiling stay as they are: the safety net and the fault backstop.
// Pure logic, no allocation, float only; shared with the host tests and the PC simulation (gov_sim).
#include <cmath>
#include <cstdint>
#include <cstring>
#include "InverseKinematics.h"
namespace r14 {
struct GovTune {
    bool on=false;
    uint8_t group[6]={1,1,0,2,2,2};   // give-up order of each pose axis (x surge, y sway, z heave, roll, pitch, yaw): 0 first
    float vmax=500000.0f;             // pulses/s a lane may run (the LIVE vmax)
    float use=0.95f;                  // share of a lane's step budget the governor plans to (the rest: IK curvature)
    int32_t travel=0;                 // pulses about the reference a leg is planned to; 0: not applied
    float rise=25.0f;                 // fastest rise of a fraction, 1/s (0 -> 1 in 40 ms)
    float ret_tau=0.03f;              // return of the given-up pose, s (as fast as the budget allows, never the wrong way)
    float still_lin=5.0f,still_ang=0.0087f;   // request speed under which the return may move on its own, mm/s, rad/s
    float ret_lin=20.0f,ret_ang=0.035f;       // fastest return on its own, mm/s, rad/s
    // At the travel edge ("heaved all the way up and asked to go right"): when the travel of a leg, not its
    // speed, cuts a later group, the axes of the first give-up group whose request is still ease back toward
    // neutral at most this fast, making room; mm/s, rad/s; 0: off.
    float yield_lin=40.0f,yield_ang=0.035f;
    // Build 34 (GOV REVIEW F1 / GOV-2): the evaluation period the budget, the rise and the return are sized
    // from, s. 0: the stage's nominal dt (div x 500 us), the governor build as it was. On the board the pose
    // task folds the 500 us notifications that arrive during an evaluation, so with the governor on an
    // evaluation comes every ~6.0 ms, not 4 ms (MEASURED, sGOVa + sGATE); the firmware's COM:GOV default is
    // the measured 5.5 ms (the 5th percentile, below the median of every run: FIX34.md). Used as at most
    // twice the nominal dt, so a period meant for div 8 never hands a short-div stage an oversized step.
    float per=0.0f;
    static constexpr int kGroups=3;
    bool valid() const {
        for(int i=0;i<6;++i)if(group[i]>=kGroups)return false;
        return vmax>=1000.0f && vmax<=500000.0f && use>0.1f && use<=1.0f && travel>=0 &&
               rise>0.0f && rise<=1000.0f && ret_tau>=0.02f && ret_tau<=10.0f && per>=0.0f && per<=0.008f &&
               still_lin>=0 && still_ang>=0 && ret_lin>=0 && ret_ang>=0 && yield_lin>=0 && yield_ang>=0;
    }
};
// The leg geometry of stewart-core calculateServoAngle(), its terms precomputed per leg.
struct GovLeg { float pcx,pcy,bcx,bcy,cst,snt; };
class PoseGovernor {
public:
    GovTune t;
    float q[6]={};          // the pose given to the IK last evaluation
    float rq[6]={};         // the request of the last evaluation
    float s[GovTune::kGroups]={1,1,1};
    int32_t c[6]={};        // the counts the IK gave for q (commit)
    float J[6][6]={};       // d counts / d pose at q (rows legs, columns pose axes), pulses per mm / per rad
    bool have=false;
    int32_t hp[6]={};       // the held counts the stage added last evaluation (re-engagement), see run()
    // What it did (since start).
    uint32_t evals=0,cut[GovTune::kGroups]={},held=0,edge=0,yielded=0;
    float s_min[GovTune::kGroups]={1,1,1};
    // Optional clock (microseconds; the firmware gives esp_timer_get_time): the time of each run().
    int64_t (*clock)()=nullptr;
    uint32_t us_last=0,us_max=0;uint64_t us_sum=0;
    float dt_used=0;        // build 34: the period the last run() planned to, s (per, capped; or the nominal dt)
    // Build 34: the real time between run() starts (the clock's), us: smallest, largest, and how many were shorter
    // than the period planned to (then the lanes had less time than the budget assumed; the lanes clip, as before).
    int64_t t_prev=0;uint32_t iv_min=0,iv_max=0,iv_short=0,iv_n=0;
    // Geometry: the stewart-core config the IK runs with; ppd = pulses per arm degree.
    void init(const StewartConfig* cfg,float ppd) {
        static const float DxMul[6]={1,1,1,-1,-1,-1},AngMul[6]={1,-1,1,1,-1,1};
        const float pi=float(IK_PI),off[6]={pi/6,pi/6,-pi/2,-pi/2,pi/6,pi/6};
        for(int i=0;i<6;++i) {
            GovLeg& g=leg[i];
            const float pa=off[i]+AngMul[i]*float(cfg->theta_r*IK_DEG_TO_RAD);
            const float ba=off[i]+AngMul[i]*float(cfg->theta_p*IK_DEG_TO_RAD);
            g.pcx=DxMul[i]*cfg->RD*cosf(pa);g.pcy=cfg->RD*sinf(pa);
            g.bcx=DxMul[i]*cfg->PD*cosf(ba);g.bcy=cfg->PD*sinf(ba);
            g.cst=cosf(cfg->theta_s[i]*float(IK_PI/180.0));g.snt=sinf(cfg->theta_s[i]*float(IK_PI/180.0));
        }
        L1=cfg->ServoArmLengthL1;L2=cfg->ConnectingArmLengthL2;H=cfg->platformHeight;
        k=float(IK_RAD_TO_DEG)*ppd;
    }
    // A run starts: the first request is taken as it is.
    void start(const GovTune& tune) {
        t=tune;have=false;evals=held=edge=yielded=0;us_last=us_max=0;us_sum=0;dt_used=0;
        t_prev=0;iv_min=iv_max=iv_short=iv_n=0;
        for(int g=0;g<GovTune::kGroups;++g){s[g]=1;cut[g]=0;s_min[g]=1;}
    }
    // Not used this evaluation (the stage eases held counts in): the next run() takes the request as it is.
    // The stage re-based (a re-engagement starts: its pose jumps to g * s with g = 0 while held counts take the
    // place of the pose): the next run() takes the request as it is, so the counts stay continuous.
    void follow(){have=false;for(int g=0;g<GovTune::kGroups;++g)s[g]=1;}
    // The IK's counts for the pose run() gave (call after every run()).
    void commit(const int32_t counts[6]){std::memcpy(c,counts,sizeof(c));}
    // One evaluation: req -> out (the pose for the IK). dt in seconds (the stage's nominal period, div x 500 us);
    // build 34: the governor plans to t.per instead when it is set, at most 2 x dt (see GovTune::per).
    // held: the counts the stage adds to the IK's this evaluation (round(b * B) of a re-engagement; null: none).
    // Their change since the last evaluation is taken out of each leg's step budget, and travel is judged on
    // the counts the leg will get (IK + held).
    void run(const float req[6],float dt,float out[6],const int32_t* held=nullptr) {
        const int64_t t0=clock?clock():0;
        int32_t h[6]={};if(held)std::memcpy(h,held,sizeof(h));
        const float dtg=t.per>0.0f?(t.per<2.0f*dt?t.per:2.0f*dt):dt;
        dt_used=dtg;
        if(clock) {
            if(t_prev) {
                const int64_t iv=t0-t_prev;const uint32_t u=uint32_t(iv<0?0:iv>0x7fffffff?0x7fffffff:iv);
                if(!iv_n || u<iv_min)iv_min=u;
                if(u>iv_max)iv_max=u;
                if(float(u)<dtg*1e6f)++iv_short;
                ++iv_n;
            }
            t_prev=t0;
        }
        step(req,dtg,out,h);
        std::memcpy(hp,h,sizeof(hp));
        if(clock){const int64_t u=clock()-t0;us_last=uint32_t(u<0?0:u);if(us_last>us_max)us_max=us_last;us_sum+=us_last;}
    }
    void step(const float req[6],float dt,float out[6],const int32_t h[6]) {
        ++evals;
        if(!t.on || !have) {
            std::memcpy(q,req,sizeof(q));std::memcpy(rq,req,sizeof(rq));std::memcpy(out,req,sizeof(q));
            have=t.on;return;
        }
        // The wanted increment per axis.
        float d[6];bool moving[6];
        for(int j=0;j<6;++j) {
            const float dr=req[j]-rq[j],e=rq[j]-q[j];
            const bool lin=j<3;
            const float still=(lin?t.still_lin:t.still_ang)*dt;
            float r=e*(dt/t.ret_tau);
            moving[j]=dr>still || dr< -still;
            if(moving[j]) {
                float x=dr+r;
                if(dr>0){if(x<0)x=0;} else {if(x>0)x=0;}   // never against the request's motion
                d[j]=x;
            } else {
                const float cap=(lin?t.ret_lin:t.ret_ang)*dt;
                if(r>cap)r=cap; else if(r< -cap)r=-cap;
                d[j]=dr+r;
            }
        }
        jac(q);
        // Per leg: the step each group asks, and the leg's interval.
        float a[GovTune::kGroups][6],lo[6],hi[6];
        const float B=t.use*t.vmax*dt;
        bool at_edge=false;
        for(int k6=0;k6<6;++k6) {
            for(int g=0;g<GovTune::kGroups;++g)a[g][k6]=0;
            for(int j=0;j<6;++j)a[t.group[j]][k6]+=J[k6][j]*d[j];
            const float dh=float(h[k6]-hp[k6]);
            lo[k6]=-B-dh;hi[k6]=B-dh;
            if(lo[k6]>0)lo[k6]=0;
            if(hi[k6]<0)hi[k6]=0;
            if(t.travel>0) {
                const float up=float(t.travel-c[k6]-h[k6]),dn=float(-t.travel-c[k6]-h[k6]);
                if(up<hi[k6])hi[k6]=up>0?up:0;   // a leg past the edge is not driven further out
                if(dn>lo[k6])lo[k6]=dn<0?dn:0;
                if(up<B || dn> -B)at_edge=true;
            }
        }
        // Caps: a fraction rises at most rise * dt.
        float cap[GovTune::kGroups],sn[GovTune::kGroups];
        for(int g=0;g<GovTune::kGroups;++g){cap[g]=s[g]+t.rise*dt;if(cap[g]>1)cap[g]=1;sn[g]=cap[g];}
        if(!fits(a,sn,lo,hi)) {
            // Give up in order: the lowest group first, down to 0 if it must, then the next.
            for(int g=0;g<GovTune::kGroups;++g) {
                sn[g]=0;
                if(!fits(a,sn,lo,hi))continue;            // even 0 of this group is not enough
                sn[g]=largest(a,sn,g,cap[g],lo,hi);
                break;
            }
        }
        bool any=false,all0=true;
        for(int g=0;g<GovTune::kGroups;++g) {
            if(sn[g]<cap[g]){++cut[g];any=true;}
            if(sn[g]>0)all0=false;
            s[g]=sn[g];if(sn[g]<s_min[g])s_min[g]=sn[g];
        }
        if(any && all0)++held;
        if(at_edge)++edge;
        // The yield: a later group cut although the speed rule alone would have let the caps through.
        float y[6]={},sy=0;
        if(at_edge && (t.yield_lin>0 || t.yield_ang>0)) {
            bool later=false;for(int g=1;g<GovTune::kGroups;++g)if(sn[g]<cap[g])later=true;
            float slo[6],shi[6];for(int k6=0;k6<6;++k6){slo[k6]=-B;shi[k6]=B;}
            if(later && fits(a,cap,slo,shi)) {
                float ay[6]={};bool any_y=false;
                for(int j=0;j<6;++j) {
                    if(t.group[j]!=0 || moving[j])continue;   // never against a moving request
                    const float r=(j<3?t.yield_lin:t.yield_ang)*dt;
                    y[j]=q[j]>r?-r:q[j]< -r?r:-q[j];
                    if(y[j]!=0)any_y=true;
                }
                if(any_y) {
                    for(int k6=0;k6<6;++k6)for(int j=0;j<6;++j)ay[k6]+=J[k6][j]*y[j];
                    sy=1;
                    for(int k6=0;k6<6;++k6) {
                        float base=0;for(int g=0;g<GovTune::kGroups;++g)base+=sn[g]*a[g][k6];
                        if(ay[k6]>0){const float x=(hi[k6]-base)/ay[k6];if(x<sy)sy=x;}
                        else if(ay[k6]<0){const float x=(lo[k6]-base)/ay[k6];if(x<sy)sy=x;}
                    }
                    if(sy<0)sy=0;
                    if(sy>0)++yielded;
                }
            }
        }
        for(int j=0;j<6;++j){q[j]+=s[t.group[j]]*d[j]+sy*y[j];out[j]=q[j];}
        std::memcpy(rq,req,sizeof(rq));
    }
    // d counts / d pose of stewart-core calculateServoAngle() at pose p (closed form; the servo clamp at
    // +-60 deg and |asin arg| >= 1 give 0, as the clamped IK does not move).
    void jac(const float p[6]) {
        const float cr=cosf(p[3]),sr=sinf(p[3]),cp=cosf(p[4]),sp=sinf(p[4]),cy=cosf(p[5]),sy=sinf(p[5]);
        const float C=L2*L2-L1*L1,tl=2.0f*L1;
        for(int i=0;i<6;++i) {
            const GovLeg& g=leg[i];
            const float px=g.pcx*cr*cy+g.pcy*(sp*sr*cr-cp*sy)+p[0];
            const float py=g.pcx*cp*sy+g.pcy*(cr*cy+sr*sp*sy)+p[1];
            const float pz=-g.pcx*sr+g.pcy*sp*cr+H+p[2];
            const float ex=px-g.bcx,ey=py-g.bcy;
            const float l=ex*ex+ey*ey+pz*pz-C,m=tl*pz,n=tl*(g.cst*ex+g.snt*ey);
            const float R2=m*m+n*n,R=sqrtf(R2),u=l/R;
            float gx=0,gy=0,gz=0;   // d alpha / d (px, py, pz)
            if(u<1.0f && u> -1.0f) {
                const float angle=asinf(u)-atan2f(n,m);
                if(angle<IK_SERVO_MAX_RAD && angle>IK_SERVO_MIN_RAD) {
                    const float ia=1.0f/sqrtf(1.0f-u*u),iR=1.0f/R,iR2=1.0f/R2;
                    // u = l / R: du = dl / R - l (m dm + n dn) / R^3
                    const float dlx=2.0f*ex,dly=2.0f*ey,dlz=2.0f*pz;
                    const float dnx=tl*g.cst,dny=tl*g.snt,dmz=tl;
                    const float w=l*iR*iR2;
                    const float dux=dlx*iR-w*(n*dnx),duy=dly*iR-w*(n*dny),duz=dlz*iR-w*(m*dmz);
                    // atan2(n, m): d = (m dn - n dm) / R^2
                    const float dtx=m*dnx*iR2,dty=m*dny*iR2,dtz=-n*dmz*iR2;
                    gx=ia*dux-dtx;gy=ia*duy-dty;gz=ia*duz-dtz;
                }
            }
            // d (px, py, pz) / d (roll, pitch, yaw) of the IK's own platform transform.
            const float xr=-g.pcx*sr*cy+g.pcy*sp*(cr*cr-sr*sr),yr=g.pcy*(-sr*cy+cr*sp*sy),zr=-g.pcx*cr-g.pcy*sp*sr;
            const float xp=g.pcy*(cp*sr*cr+sp*sy),yp=-g.pcx*sp*sy+g.pcy*sr*cp*sy,zp=g.pcy*cp*cr;
            const float xy=-g.pcx*cr*sy-g.pcy*cp*cy,yy=g.pcx*cp*cy+g.pcy*(-cr*sy+sr*sp*cy);
            J[i][0]=k*gx;J[i][1]=k*gy;J[i][2]=k*gz;
            J[i][3]=k*(gx*xr+gy*yr+gz*zr);
            J[i][4]=k*(gx*xp+gy*yp+gz*zp);
            J[i][5]=k*(gx*xy+gy*yy);
        }
    }
private:
    GovLeg leg[6]={};
    float L1=0,L2=0,H=0,k=0;
    static bool fits(const float a[][6],const float* sg,const float* lo,const float* hi) {
        for(int k6=0;k6<6;++k6) {
            float x=0;for(int g=0;g<GovTune::kGroups;++g)x+=sg[g]*a[g][k6];
            if(x>hi[k6] || x<lo[k6])return false;
        }
        return true;
    }
    // The largest sg[g] in [0, top] keeping every leg inside (sg[g] = 0 fits).
    static float largest(const float a[][6],const float* sg,int g,float top,const float* lo,const float* hi) {
        float best=top;
        for(int k6=0;k6<6;++k6) {
            float base=0;for(int h=0;h<GovTune::kGroups;++h)if(h!=g)base+=sg[h]*a[h][k6];
            const float ag=a[g][k6];
            if(ag>0){const float x=(hi[k6]-base)/ag;if(x<best)best=x;}
            else if(ag<0){const float x=(lo[k6]-base)/ag;if(x<best)best=x;}
        }
        return best<0?0:best;
    }
};
}
