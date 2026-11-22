// r14-geom60: what platform motion puts the arms at 60 degrees, and does the geometry allow it (build 29).
//
// The firmware's own IK path (stewart-core calculateAllServoAngles on the default StewartConfig, gear 2,
// counts = (angle - home angle) * 694.44 per degree, the IK limit flag at +-60 degrees ABSOLUTE as in
// StepDirRuntime.cpp), checked against the same geometry in double:
//   - rod residual: | |arm tip - ball joint| - L2 | for the IK's arm angle (0: the IK pose is reachable;
//     calculateServoAngle clamps its asin silently, so an unreachable pose shows only here);
//   - transmission angle: between the arm (shaft to tip) and the rod (tip to ball joint); 90 is best,
//     near 0 or 180 the leg is at its singular (straight) position;
//   - rod-end swivel from the home direction, at the arm tip (arm frame) and at the ball joint (platform
//     frame), as r14-live6-sim reports them;
//   - the arm itself: angle from home, counts, against the LIVE limit 41000 (59.04 deg) and the IK flag.
// Scans: pure heave up and down; roll, pitch, yaw, surge, sway alone; heave combined with roll and pitch;
// a grid of heave x roll x pitch for the envelope inside 41000 counts on all six arms.
// Output: text on stdout. Exit 0. SIMULATION only: nothing here touches a board.
#include "InverseKinematics.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

static StewartConfig geo;
static PlatformDef plat;
static float home_a[6];
constexpr double kLimit=41000;          // r14m0::kLiveLimitMax
struct Leg { double deg[6],counts[6],resid[6],trans[6],tip[6],ball[6],oop[6],rigid=0,fk_res=0,fk_joint=0; int ik_flag=0; };
constexpr double kResid=0.1;   // mm: the float IK's own error is about 0.01 mm
struct V3{double x,y,z;};
static V3 sub(V3 a,V3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
static double dot(V3 a,V3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static double nrm(V3 a){return std::sqrt(dot(a,a));}
static double ang(V3 a,V3 b){double c=dot(a,b)/(nrm(a)*nrm(b));c=c>1?1:c<-1?-1:c;return std::acos(c)*IK_RAD_TO_DEG;}
static void rot(const double p[6],double R[3][3]) {
    const double cr=std::cos(p[3]),sr=std::sin(p[3]),cp=std::cos(p[4]),sp=std::sin(p[4]),cy=std::cos(p[5]),sy=std::sin(p[5]);
    R[0][0]=cy*cp;R[0][1]=cy*sp*sr-sy*cr;R[0][2]=cy*sp*cr+sy*sr;
    R[1][0]=sy*cp;R[1][1]=sy*sp*sr+cy*cr;R[1][2]=sy*sp*cr-cy*sr;
    R[2][0]=-sp;R[2][1]=cp*sr;R[2][2]=cp*cr;
}
static V3 plat_joint(const double p[6],int k) {
    double R[3][3];rot(p,R);const ActuatorDef& a=plat.actuators[k];
    const double px=a.plat_pos[0],py=a.plat_pos[1],pz=a.plat_pos[2];
    return {R[0][0]*px+R[0][1]*py+R[0][2]*pz+p[0],R[1][0]*px+R[1][1]*py+R[1][2]*pz+p[1],R[2][0]*px+R[2][1]*py+R[2][2]*pz+plat.home_height+p[2]};
}
// The ball joint where the FIRMWARE's IK puts it (stewart-core calculateServoAngle, the compact form, its own
// platform-pivot formula copied term for term in double). That formula is a rigid rotation only to first order
// in roll and pitch; rigid_err() below says how far the six joints it asks for are from one rigid platform.
static V3 plat_joint_fw(const double p[6],int k) {
    const ActuatorDef& a=plat.actuators[k];
    const double x=a.plat_pos[0],y=a.plat_pos[1];
    const double px=x*std::cos(p[3])*std::cos(p[5])+y*(std::sin(p[4])*std::sin(p[3])*std::cos(p[3])-std::cos(p[4])*std::sin(p[5]))+p[0];
    const double py=x*std::cos(p[4])*std::sin(p[5])+y*(std::cos(p[3])*std::cos(p[5])+std::sin(p[3])*std::sin(p[4])*std::sin(p[5]))+p[1];
    const double pz=-x*std::sin(p[3])+y*std::sin(p[4])*std::cos(p[3])+plat.home_height+p[2];
    return {px,py,pz};
}
static double rigid_err(const double p[6]) {
    const double z[6]={0,0,0,0,0,0};double m=0;
    for(int i=0;i<6;++i)for(int j=i+1;j<6;++j)
        m=std::max(m,std::fabs(nrm(sub(plat_joint_fw(p,i),plat_joint_fw(p,j)))-nrm(sub(plat_joint_fw(z,i),plat_joint_fw(z,j)))));
    return m;
}
static V3 arm_tip(int k,double alpha) {
    const ActuatorDef& a=plat.actuators[k];
    return {a.base_pos[0]+a.L1*std::cos(alpha)*std::cos(a.beta),a.base_pos[1]+a.L1*std::cos(alpha)*std::sin(a.beta),a.base_pos[2]+a.L1*std::sin(alpha)};
}
static V3 arm_frame(int k,double alpha,V3 v) {
    const ActuatorDef& a=plat.actuators[k];
    const V3 u={std::cos(alpha)*std::cos(a.beta),std::cos(alpha)*std::sin(a.beta),std::sin(alpha)};
    const V3 s={-std::sin(a.beta),std::cos(a.beta),0};
    const V3 w={u.y*s.z-u.z*s.y,u.z*s.x-u.x*s.z,u.x*s.y-u.y*s.x};
    return V3{dot(v,u),dot(v,s),dot(v,w)};
}
static V3 plat_frame(const double q[6],V3 v){double R[3][3];rot(q,R);return V3{R[0][0]*v.x+R[1][0]*v.y+R[2][0]*v.z,R[0][1]*v.x+R[1][1]*v.y+R[2][1]*v.z,R[0][2]*v.x+R[1][2]*v.y+R[2][2]*v.z};}
static V3 rod0_arm[6],rod0_plat[6];

// pose: x y z mm, roll pitch yaw deg (converted here).
static Leg leg(const double pose_deg[6]) {
    Leg L;float pf[6];double p[6];
    for(int i=0;i<6;++i){p[i]=i<3?pose_deg[i]:pose_deg[i]*IK_DEG_TO_RAD;pf[i]=float(p[i]);}
    float a[6];calculateAllServoAngles(pf,&geo,a);
    for(int k=0;k<6;++k) {
        if(a[k]<=IK_SERVO_MIN_RAD || a[k]>=IK_SERVO_MAX_RAD)L.ik_flag|=1<<k;
        L.deg[k]=(double(a[k])-double(home_a[k]))*IK_RAD_TO_DEG;
        L.counts[k]=std::lround((a[k]-home_a[k])*(float)IK_RAD_TO_DEG*geo.steps_per_degree);
        const V3 tip=arm_tip(k,a[k]),j=plat_joint_fw(p,k);const ActuatorDef& d=plat.actuators[k];
        const V3 rod=sub(j,tip),arm=sub(tip,V3{d.base_pos[0],d.base_pos[1],d.base_pos[2]});
        L.resid[k]=std::fabs(nrm(rod)-double(d.L2));
        L.trans[k]=ang(arm,rod);
        const V3 ra=arm_frame(k,a[k],rod);L.tip[k]=ang(ra,rod0_arm[k]);
        // out of the arm's plane: the change of the rod's angle to the shaft axis (the swivel a rod end bolted
        // parallel to the shaft must take; the turn about the bolt itself is free)
        L.oop[k]=std::fabs(std::asin(ra.y/nrm(ra))-std::asin(rod0_arm[k].y/nrm(rod0_arm[k])))*IK_RAD_TO_DEG;
        L.ball[k]=ang(plat_frame(p,rod),rod0_plat[k]);
    }
    L.rigid=rigid_err(p);
    // Forward kinematics of the six arm angles on the rigid platform (Newton on a rigid pose q, rot() of this
    // file): the pose the platform really takes for these counts. fk_res: rod-length residual left (0: a pose
    // exists); fk_joint: the largest distance of a ball joint from where the firmware's IK asked for it.
    {
        double q[6]={p[0],p[1],p[2],0,0,p[5]};
        auto res=[&](const double x[6],double r[6]){for(int k=0;k<6;++k)r[k]=nrm(sub(plat_joint(x,k),arm_tip(k,a[k])))-double(plat.actuators[k].L2);};
        double r[6];double m=1e9;
        for(int it=0;it<50;++it) {
            res(q,r);m=0;for(int k=0;k<6;++k)m=std::max(m,std::fabs(r[k]));
            if(m<1e-7)break;
            double J[6][7];
            for(int j=0;j<6;++j){double x2[6];std::memcpy(x2,q,sizeof(x2));const double h=j<3?1e-4:1e-6;x2[j]+=h;double r2[6];res(x2,r2);for(int k=0;k<6;++k)J[k][j]=(r2[k]-r[k])/h;}
            for(int k=0;k<6;++k)J[k][6]=-r[k];
            bool sing=false;
            for(int c=0;c<6 && !sing;++c){int mx=c;for(int rr=c+1;rr<6;++rr)if(std::fabs(J[rr][c])>std::fabs(J[mx][c]))mx=rr;
                if(std::fabs(J[mx][c])<1e-12){sing=true;break;}
                if(mx!=c)for(int jj=0;jj<7;++jj)std::swap(J[c][jj],J[mx][jj]);
                for(int rr=0;rr<6;++rr)if(rr!=c){const double f=J[rr][c]/J[c][c];for(int jj=c;jj<7;++jj)J[rr][jj]-=f*J[c][jj];}}
            if(sing)break;
            for(int j=0;j<6;++j)q[j]+=J[j][6]/J[j][j];
        }
        L.fk_res=m;L.fk_joint=0;
        for(int k=0;k<6;++k)L.fk_joint=std::max(L.fk_joint,nrm(sub(plat_joint(q,k),plat_joint_fw(p,k))));
    }
    return L;
}
static double worst(const double v[6],bool absval=true){double m=0;for(int k=0;k<6;++k)m=std::max(m,absval?std::fabs(v[k]):v[k]);return m;}
static double tmin(const Leg& L){double m=180;for(int k=0;k<6;++k)m=std::min(m,std::min(L.trans[k],180-L.trans[k]));return m;}
static bool ok(const Leg& L){return L.ik_flag==0 && worst(L.resid)<kResid;}
static void print(const char* tag,const double pose[6],const Leg& L) {
    std::printf("%-26s pose %7.1f %7.1f %7.1f mm %6.2f %6.2f %6.2f deg | arms deg",tag,pose[0],pose[1],pose[2],pose[3],pose[4],pose[5]);
    for(int k=0;k<6;++k)std::printf(" %+6.2f",L.deg[k]);
    std::printf(" | max counts %6.0f | IK flag 0x%02x resid %.3f mm rigid %.2f mm FK res %.3f joint off %.2f mm | trans min %5.1f | tip total %5.2f out-of-plane %5.2f | ball %5.2f\n",
        worst(L.counts),L.ik_flag,worst(L.resid),L.rigid,L.fk_res,L.fk_joint,tmin(L),worst(L.tip,false),worst(L.oop,false),worst(L.ball,false));
}
// Along one direction d (unit per step), the furthest scale s in [0,smax] with every arm <= limit counts
// and the pose valid (bisection on the first failure from 0).
static double reach(const double d[6],double smax,double limit,double* stop_kind) {
    auto good=[&](double s){double p[6];for(int i=0;i<6;++i)p[i]=d[i]*s;const Leg L=leg(p);return ok(L) && worst(L.counts)<=limit;};
    double lo=0,hi=smax;
    // first failure by scan (fine), then bisect
    const int n=4000;double prev=0;
    for(int i=1;i<=n;++i){const double s=smax*i/n;if(!good(s)){hi=s;lo=prev;break;}prev=s;if(i==n){*stop_kind=0;return smax;}}
    for(int it=0;it<60;++it){const double m=0.5*(lo+hi);if(good(m))lo=m;else hi=m;}
    double p[6];for(int i=0;i<6;++i)p[i]=d[i]*hi;const Leg L=leg(p);
    *stop_kind=!ok(L)?(L.ik_flag?2:3):1;   // 1 counts limit, 2 IK flag (+-60 absolute), 3 unreachable
    return lo;
}
int main() {
    initDefaultStewartConfig(&geo);geo.virtual_gear=2.0f;computeStepsPerDegree(&geo);
    buildPlatformFromConfig(&geo,&plat);
    const float z0[6]={0,0,0,0,0,0};calculateAllServoAngles(z0,&geo,home_a);
    {const double z[6]={0,0,0,0,0,0};for(int k=0;k<6;++k){const V3 rod=sub(plat_joint(z,k),arm_tip(k,home_a[k]));rod0_arm[k]=arm_frame(k,home_a[k],rod);rod0_plat[k]=plat_frame(z,rod);}}
    std::printf("r14-geom60 (SIMULATION): stewart-core default geometry, gear 2, %.4f pulses per arm degree\n",geo.steps_per_degree);
    std::printf("geometry: RD %.2f PD %.2f L1 %.2f L2 %.2f home height %.3f mm, theta_r %.1f theta_p %.1f\n",
        geo.RD,geo.PD,geo.ServoArmLengthL1,geo.ConnectingArmLengthL2,geo.platformHeight,geo.theta_r,geo.theta_p);
    std::printf("home arm angles (absolute, deg):");for(int k=0;k<6;++k)std::printf(" %+.3f",home_a[k]*IK_RAD_TO_DEG);std::printf("\n");
    std::printf("IK flag at +-60.000 deg absolute (IK_SERVO_MIN/MAX_RAD); LIVE limit %.0f counts = %.3f deg from home\n",kLimit,kLimit/geo.steps_per_degree);
    {const double z[6]={0,0,0,0,0,0};print("home",z,leg(z));}
    const char* names[6]={"surge x","sway y","heave z","roll","pitch","yaw"};
    std::printf("\n-- one axis at a time: the furthest move with every arm <= %.0f counts and the pose valid --\n",kLimit);
    std::printf("   (stop: 0 not reached in the scan range, 1 counts limit, 2 IK flag, 3 rod cannot reach)\n");
    for(int ax=0;ax<6;++ax)for(int sg:{+1,-1}) {
        double d[6]={0,0,0,0,0,0};d[ax]=sg;double kind=0;
        const double smax=ax<3?400:60;
        const double s=reach(d,smax,kLimit,&kind);
        double p[6]={0,0,0,0,0,0};p[ax]=sg*s;
        char tag[64];std::snprintf(tag,sizeof(tag),"%s %c (stop %d)",names[ax],sg>0?'+':'-',int(kind));print(tag,p,leg(p));
    }
    std::printf("\n-- pure heave: arm angle (all six alike) against heave --\n");
    for(double z=-260;z<=260;z+=20){double p[6]={0,0,z,0,0,0};char tag[32];std::snprintf(tag,sizeof(tag),"heave %+.0f",z);print(tag,p,leg(p));}
    // The heave that gives 59.04 deg (41000 counts) and the arm angle steps of the owner's 50 % ladder.
    std::printf("\n-- heave for given arm angles (the bench ladder, 50 %% steps) --\n");
    for(double target:{10.0,15.0,22.0,33.0,50.0,59.0}) for(int sg:{+1,-1}) {
        double lo=0,hi=400*sg;
        for(int it=0;it<80;++it){const double m=0.5*(lo+hi);double p[6]={0,0,m,0,0,0};const Leg L=leg(p);if(std::fabs(L.deg[0])<target)lo=m;else hi=m;}
        double p[6]={0,0,lo,0,0,0};char tag[48];std::snprintf(tag,sizeof(tag),"arm %c%.0f deg by heave",sg>0?'+':'-',target);print(tag,p,leg(p));
    }
    std::printf("\n-- heave combined with roll and pitch: furthest along each direction --\n");
    struct Dir{const char* n;double d[6];};
    const Dir dirs[]={
        {"heave+ & roll+ (1mm:0.1deg)",{0,0,1,0.1,0,0}},{"heave+ & pitch+",{0,0,1,0,0.1,0}},{"heave- & roll+",{0,0,-1,0.1,0,0}},
        {"heave- & pitch+",{0,0,-1,0,0.1,0}},{"roll+ & pitch+",{0,0,0,1,1,0}},{"heave+ roll+ pitch+",{0,0,1,0.1,0.1,0}},
        {"sway+ & roll- (tilt coord)",{0,1,0,-0.1,0,0}},{"surge+ & pitch+ (tilt coord)",{1,0,0,0,0.1,0}},
        {"heave- roll- pitch- yaw+",{0,0,-1,-0.1,-0.1,0.1}},
    };
    for(const Dir& dd:dirs){double kind=0;const double s=reach(dd.d,400,kLimit,&kind);double p[6];for(int i=0;i<6;++i)p[i]=dd.d[i]*s;char tag[64];std::snprintf(tag,sizeof(tag),"%s (stop %d)",dd.n,int(kind));print(tag,p,leg(p));}
    // Grid: heave x roll x pitch, how much of it is inside 41000 on all six and valid; the worst swivel
    // and transmission inside.
    std::printf("\n-- grid heave -240..240 step 10 mm x roll -30..30 x pitch -30..30 step 2 deg (yaw 0, x y 0) --\n");
    long in=0,all=0,counts_out=0,flag=0,unreach=0;double tipmax=0,ballmax=0,transmin=180,oopmax=0;
    for(double z=-240;z<=240;z+=10)for(double r=-30;r<=30;r+=2)for(double q=-30;q<=30;q+=2) {
        const double p[6]={0,0,z,r,q,0};const Leg L=leg(p);++all;
        if(L.ik_flag)++flag;
        if(worst(L.resid)>=kResid)++unreach;
        if(!ok(L))continue;
        if(worst(L.counts)>kLimit){++counts_out;continue;}
        ++in;tipmax=std::max(tipmax,worst(L.tip,false));oopmax=std::max(oopmax,worst(L.oop,false));ballmax=std::max(ballmax,worst(L.ball,false));transmin=std::min(transmin,tmin(L));
    }
    std::printf("grid points %ld: valid and inside 41000 counts %ld; valid but past 41000 %ld; IK flag %ld; rod cannot reach %ld\n",all,in,counts_out,flag,unreach);
    std::printf("inside the envelope: rod at the arm tip, total turn max %.2f deg (out of the arm plane %.2f), at the ball joint max %.2f deg; transmission margin min %.1f deg (arm to rod, from straight)\n",tipmax,oopmax,ballmax,transmin);
    // The pose the LIVE6 cue scale calls 100 %: 177 mm and 16 deg (COM:CUE? lin_um=177000 ang_urad=279253, MEASURED on COM10).
    std::printf("\n-- the cue scale (100 %% = 177 mm, 16.0 deg; COM:CUE? on COM10) --\n");
    for(int ax=0;ax<6;++ax)for(double pct:{25.0,50.0,100.0}){double p[6]={0,0,0,0,0,0};p[ax]=(ax<3?177.0:16.0)*pct/100.0;char tag[48];std::snprintf(tag,sizeof(tag),"%s %.0f %%",names[ax],pct);print(tag,p,leg(p));}
    return 0;
}
