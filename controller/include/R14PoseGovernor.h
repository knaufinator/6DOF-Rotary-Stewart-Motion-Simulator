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
//   acc rule (build 34b, GovTune::acc, acc_use > 0)   the lane's accel rule |S40_b - S40_(b-20)| <= acc_use * acc
//                                                      (R14StreamM0Model.h LiveShaper) on each of the next 20
//                                                      blocks, judged on a model of the lane (below)
// The lanes (LiveShaper) and the divergence ceiling stay as they are: the safety net and the fault backstop.
// Build 34b (GATE_FEAT D1, 2026-11-23): build 34 budgeted the rate rule only. With the lanes' acc at 5000 (the
// rig's proven value) a planned reversal that the rate rule allows (+2,600 -> -2,600 pulses in two evaluations)
// breaks the accel rule; each lane then clips on its own and the six legs leave the IK pose (19-64 divergence
// events per lap at gain 1.0, SIMULATION). The acc budget models each leg's lane as the firmware's chase: the
// lane runs at most vmax/2000 pulses per 500 us block toward the newest target the governor gave (front-loaded;
// css 0), block by block, over the real time between evaluations (the clock's interval; without a clock the
// nominal dt), with the lane's own accel clip (so the model stays where the lane is when the lane clips). The
// step of a leg this evaluation is then held inside the interval that keeps |S20_b - S20_(b-40)| <= acc_use * acc
// on each of the next 20 blocks (S20: net pulses of the last 10 ms; the lane's S40_b - S40_(b-20) is exactly that
// difference): the blocks of the period planned, and after it the lane holding at the new target, so the next
// evaluation can always still tell it to hold. The interval is exact for the model; 0 stays inside it, as for the
// speed interval. acc_use = 0 (or acc = 0): build 34 bit for bit.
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
    // Build 34b (GATE_FEAT D1): the lanes' accel rule. acc: the LIVE run's acc, pulses (|S40_b - S40_(b-20)|; the
    // firmware fills it at the arm from the run's LiveParams); acc_use: the share of it the governor plans to
    // (COM:GOV ause, per mille); either 0: not applied (build 34 exactly).
    float acc=0.0f;
    float acc_use=0.0f;
    bool acc_on() const {return acc>0.0f && acc_use>0.0f;}
    static constexpr int kGroups=3;
    static constexpr int kAccRing=64;      // blocks of lane history (the rule looks 59 back)
    static constexpr int kAccPlanMax=16;   // blocks of one planned period at most (8 ms)
    static constexpr int kAccLook=20;      // blocks judged from the evaluation on (the period, then the hold)
    bool valid() const {
        for(int i=0;i<6;++i)if(group[i]>=kGroups)return false;
        return vmax>=1000.0f && vmax<=500000.0f && use>0.1f && use<=1.0f && travel>=0 &&
               rise>0.0f && rise<=1000.0f && ret_tau>=0.02f && ret_tau<=10.0f && per>=0.0f && per<=0.008f &&
               still_lin>=0 && still_ang>=0 && ret_lin>=0 && ret_ang>=0 && yield_lin>=0 && yield_ang>=0 &&
               acc>=0.0f && acc<=10000.0f && (acc_use==0.0f || (acc_use>=0.1f && acc_use<=1.0f));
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
    // Build 34b: the lane model of the acc budget (per leg): the target the lane chases (the counts committed plus
    // the held counts), where the modelled lane stands, and its last kAccRing block steps. acc_bind: evaluations in
    // which the acc interval was narrower than the speed interval for some leg; acc_inf: leg-evaluations in which
    // the lane's own history leaves no step inside the rule (then that leg is planned to the speed rule alone, and
    // the lane's rule acts as before).
    float lt[6]={},lm[6]={};float lr[6][GovTune::kAccRing]={},ls[6][GovTune::kAccRing]={};uint32_t lb=0;bool lhave=false;
    uint32_t acc_bind=0,acc_inf=0;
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
        lhave=false;lb=0;acc_bind=acc_inf=0;std::memset(lr,0,sizeof(lr));std::memset(ls,0,sizeof(ls));std::memset(lt,0,sizeof(lt));std::memset(lm,0,sizeof(lm));
    }
    // Not used this evaluation (the stage eases held counts in): the next run() takes the request as it is.
    // The stage re-based (a re-engagement starts: its pose jumps to g * s with g = 0 while held counts take the
    // place of the pose): the next run() takes the request as it is, so the counts stay continuous.
    void follow(){have=false;for(int g=0;g<GovTune::kGroups;++g)s[g]=1;}
    // The IK's counts for the pose run() gave (call after every run()).
    void commit(const int32_t counts[6]) {
        std::memcpy(c,counts,sizeof(c));
        // Build 34b: the lanes' new targets (IK + held). The first ones are where the lanes stand (a run starts there).
        for(int k6=0;k6<6;++k6){lt[k6]=float(counts[k6]+hp[k6]);if(!lhave)lm[k6]=lt[k6];}
        lhave=true;
    }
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
        float iv_s=dt;   // build 34b: the time the lanes had since the last run() (the clock's, else the nominal dt)
        if(clock) {
            if(t_prev) {
                const int64_t iv=t0-t_prev;const uint32_t u=uint32_t(iv<0?0:iv>0x7fffffff?0x7fffffff:iv);
                if(!iv_n || u<iv_min)iv_min=u;
                if(u>iv_max)iv_max=u;
                if(float(u)<dtg*1e6f)++iv_short;
                ++iv_n;iv_s=float(u)*1e-6f;
            }
            t_prev=t0;
        }
        if(t.acc_on() && lhave)lane_run(blocks(iv_s,GovTune::kAccRing));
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
        bool acc_tight=false;
        for(int k6=0;k6<6;++k6) {
            for(int g=0;g<GovTune::kGroups;++g)a[g][k6]=0;
            for(int j=0;j<6;++j)a[t.group[j]][k6]+=J[k6][j]*d[j];
            const float dh=float(h[k6]-hp[k6]);
            lo[k6]=-B-dh;hi[k6]=B-dh;
            if(t.acc_on() && lhave) {   // build 34b: the lane's accel rule over the next blocks
                float alo,ahi;
                if(acc_interval(k6,alo,ahi)) {
                    // the lane's whole move this period = its residual + the IK step + the held change
                    const float r0=lt[k6]-lm[k6];
                    const float l2=alo-r0-dh,h2=ahi-r0-dh;
                    if(l2>lo[k6]){lo[k6]=l2;acc_tight=true;}
                    if(h2<hi[k6]){hi[k6]=h2;acc_tight=true;}
                } else ++acc_inf;
            }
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
        if(acc_tight)++acc_bind;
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
    // Build 34b: whole 500 us blocks in a period of sec seconds, 1..cap.
    static int blocks(float sec,int cap){const int n=int(sec*2000.0f+0.5f);return n<1?1:n>cap?cap:n;}
    // Build 34b: the modelled lanes run n blocks toward their targets (the firmware's chase, css 0): the rate rule,
    // then the lane's own accel clip (LiveShaper::step order). ls: the S20 after each block (the rule's reference).
    void lane_run(int n) {
        const float vb=t.vmax*(1.0f/2000.0f),A=t.acc;const uint32_t M=uint32_t(GovTune::kAccRing-1);
        for(int j=0;j<n;++j) {
            const uint32_t ix=lb&M;
            for(int k6=0;k6<6;++k6) {
                const float s20=lb>=1u?ls[k6][(lb-1u)&M]:0.0f,old=lb>=20u?lr[k6][(lb-20u)&M]:0.0f,ref=lb>=40u?ls[k6][(lb-40u)&M]:0.0f;
                const float H=s20-old;   // the last 19 blocks
                float e=lt[k6]-lm[k6];if(e>vb)e=vb; else if(e< -vb)e=-vb;
                const float alo=ref-A-H,ahi=ref+A-H;
                if(e<alo)e=alo; else if(e>ahi)e=ahi;
                lm[k6]+=e;lr[k6][ix]=e;ls[k6][ix]=H+e;
            }
            ++lb;
        }
    }
    // Build 34b: the interval of the lane's whole move y from now (front-loaded at the rate rule, then holding:
    // cum_j = clip(y, +-vb (j+1)) after block j) that keeps -A <= S20_j - S20_(j-40) <= A, A = acc_use * acc, on each
    // of the next kAccLook blocks (S20: net of the last 20 blocks; the lane's S40_b - S40_(b-20) is exactly that).
    // For j < 20 the window holds cum_j plus history only, and cum_j is monotone in y, so each block gives an
    // interval of y; the result is their intersection. False: no y fits (the lane's own history already breaks the
    // rule there: that leg is planned to the speed rule alone and the lane's rule acts, as before).
    bool acc_interval(int k6,float& ylo,float& yhi) const {
        static_assert(GovTune::kAccLook<=20,"the window of a judged block holds the new blocks and history only");
        const float vb=t.vmax*(1.0f/2000.0f),A=t.acc*t.acc_use,inf=1e30f;const int n=GovTune::kAccLook;
        const float* r=lr[k6];const uint32_t M=uint32_t(GovTune::kAccRing-1);
        auto at=[&](int back)->float{return int64_t(lb)-int64_t(back)<0?0.0f:r[(lb-uint32_t(back))&M];};   // back >= 1
        float H=0,R=0;
        for(int i=1;i<=19;++i)H+=at(i);          // block j = 0: blocks lb-19 .. lb-1 are in its last 20
        for(int i=40;i<=59;++i)R+=at(i);         // and lb-59 .. lb-40 in the 20 that are 40 blocks before
        ylo=-inf;yhi=inf;
        for(int j=0;j<n;++j) {
            const float K=H-R,m=vb*float(j+1),l=-A-K,u=A-K;
            if(l>m || u< -m)return false;
            if(l> -m && l>ylo)ylo=l;
            if(u<m && u<yhi)yhi=u;
            // block j+1: the oldest history block leaves its last 20; the window 40 before moves on by one
            if(j+1<n){H-=at(19-j);R+=at(39-j)-at(59-j);}
        }
        return ylo<=yhi;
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
