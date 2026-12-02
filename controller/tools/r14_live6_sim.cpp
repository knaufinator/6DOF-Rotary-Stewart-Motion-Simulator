// r14-live6-sim: the PC simulation of a six-axis LIVE run (build 28, design review change 1a).
//
// The COM:RAW frames of an app capture (r14.log: "t TX hex COM:RAW tok id iv n s0..s5") through the code the board
// runs: r14::CueStage (R14CueStage.h), r14::PoseStage (all six axes, mask 63) with the stewart-core IK, the
// pose task's put6 of every evaluation (div ticks of 500 us), and r14m0::LiveGen6 once a 500 us block, closed on
// its own planned counts (no renderer cut: the cut only shortens a reversal block). Ideal timing: one frame
// at its capture time, no USB or task delays.
// Per block it records, over the six legs:
//   e[a] = |goal[a] - P[a]|  (goal: the newest IK set; P: the counts the generator planned)
//   spread = max e - min e   (the figure the divergence ceiling div_max judges)
// and for every block (or every --fk-every-th) the reached six-count set is checked by forward kinematics:
// the pose whose six rods have their length L2 for the six arm angles of the set (Newton on the pose, the
// arm tips from stewart-core's actuator geometry). Reported: the rod-length residual left (0: a pose exists),
// how far that pose is from the IK pose of the goal set, and the rod-end swivel angles at both ends against
// the largest the goal poses of the same run need (the arm-tip and the platform ball joint, angle of the rod
// from its home direction in each joint's own frame). The rod-end limit of the hardware is not in the code:
// the comparison is "no more than the IK poses already ask for" (REASONED proxy, labelled as such).
//
//   r14-live6-sim CAP.log [--preset N] [--gain G] [--lim PCT] [--lp HZ] [--hz HZ] [--rate N] [--window N] [--div N]
//                 [--in-ms MS] [--out-ms MS] [--gap-ms MS] [--limit N] [--vmax N] [--w20 N] [--acc N] [--w100 N]
//                 [--stale MS] [--div-max N] [--fk-every N] [--csv FILE] [--win N] [--tilt ...]
//                 [--gear 1|2] [--unbounded] [--css 0|1] [--ax AXIS GAIN_MILLI LP_MHZ]... [--ax-reset]
// Build 35: --ax sets one axis's COM:CUEAX values (R14CueAxes.h parser, axis 0..5 or surge..yaw; lp -1 = follow
// --lp / COM:CUE), after the capture's own COM:CUEAX lines (taken as the board takes them); --ax-reset = unset all.
// Build 36: --live T_S "TAIL" (repeatable) applies a COM:CUELIVE line (TAIL: what follows "COM:CUELIVE ") before the
// first frame at or after T_S seconds from the first frame; --live-n N "TAIL" before frame index N; --env "TAIL" sets a
// field of the envelope (COM:CUEENV tail). The capture's own TX COM:CUELIVE / COM:CUEENV lines are taken at their log
// time. Each change goes through r14::cuelive::refusal as on the board (no envelope: refused NO_ENVELOPE) and then
// CueStage::live_set. Printed (lines starting "live "): every change with its frame, and per segment between changes the
// largest |goal - P| (lag), the largest spread, and the goal's largest change and second difference per pose evaluation
// (continuity). Nothing live: every other output and the csv are build 35's.
// Build 31css: --css 1 runs LiveGen6 with the coherent speed scale (LiveParams::css, COM:LIVE6CFG css 1).
// Build 30: --gear sets the drive gear (stewart-core virtual_gear: the IK's pulses per degree, and the bounds
// of R14Gear.h). Limits and windows given are pulses at that gear. --unbounded skips r14m0::live_refusal (an
// envelope the board would refuse, e.g. w20 7600 at gear 1: SIMULATION of a what-if only).
// Speeds: per lane the most pulses in one block (x 2000 = pps), and the most net pulses in any 20 ms, as arm
// degrees a second at the gear.
// Defaults are the capture's own COM:CUE / COM:TUNE / COM:STREAM LIVE lines when present.
// Output: summary lines on stdout. Exit 0 when the simulation ran.
#include "R14CueStage.h"
#include "R14CueAxes.h"
#include "R14CueLive.h"
#include "R14PoseStage.h"
#include "R14StreamM0Model.h"
#include "R14Gear.h"
#include "InverseKinematics.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
using namespace r14;

static StewartConfig geo;
static PlatformDef plat;
static float home_a[6];
static int ik(const float* pose,int32_t* counts) {
    float a[6];int limited=0;calculateAllServoAngles(pose,&geo,a);
    for(int i=0;i<6;++i) {
        if(a[i]<=IK_SERVO_MIN_RAD || a[i]>=IK_SERVO_MAX_RAD)limited|=1<<i;
        counts[i]=(int32_t)lroundf((a[i]-home_a[i])*(float)IK_RAD_TO_DEG*geo.steps_per_degree);
    }
    return limited;
}
// The geometry in double for the forward kinematics.
struct V3{double x,y,z;};
static V3 sub(V3 a,V3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
static double dot(V3 a,V3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static double nrm(V3 a){return std::sqrt(dot(a,a));}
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
static V3 arm_tip(int k,double alpha) {
    const ActuatorDef& a=plat.actuators[k];
    return {a.base_pos[0]+a.L1*std::cos(alpha)*std::cos(a.beta),a.base_pos[1]+a.L1*std::cos(alpha)*std::sin(a.beta),a.base_pos[2]+a.L1*std::sin(alpha)};
}
static double alpha_of(int k,double counts){return double(home_a[k])+counts/double(geo.steps_per_degree)*IK_DEG_TO_RAD;}
// Rod-length errors of a pose for six arm angles (mm).
static void resid(const double p[6],const double al[6],double r[6]) {
    for(int k=0;k<6;++k)r[k]=nrm(sub(plat_joint(p,k),arm_tip(k,al[k])))-double(plat.actuators[k].L2);
}
static bool solve6(double A[6][6],double b[6],double x[6]) {
    int piv[6];for(int i=0;i<6;++i)piv[i]=i;
    for(int c=0;c<6;++c) {
        int m=c;for(int r=c+1;r<6;++r)if(std::fabs(A[r][c])>std::fabs(A[m][c]))m=r;
        if(std::fabs(A[m][c])<1e-12)return false;
        if(m!=c){for(int j=0;j<6;++j)std::swap(A[c][j],A[m][j]);std::swap(b[c],b[m]);}
        for(int r=c+1;r<6;++r){const double f=A[r][c]/A[c][c];for(int j=c;j<6;++j)A[r][j]-=f*A[c][j];b[r]-=f*b[c];}
    }
    for(int r=5;r>=0;--r){double s=b[r];for(int j=r+1;j<6;++j)s-=A[r][j]*x[j];x[r]=s/A[r][r];}
    return true;
}
// Forward kinematics: the pose whose rods fit the six arm angles, from a start pose. -> max |rod error| (mm).
static double fk(const double al[6],double p[6]) {
    double r[6];
    for(int it=0;it<30;++it) {
        resid(p,al,r);
        double m=0;for(int k=0;k<6;++k)m=std::max(m,std::fabs(r[k]));
        if(m<1e-7)return m;
        double J[6][6];
        for(int j=0;j<6;++j) {
            double q[6];std::memcpy(q,p,sizeof(q));const double h=j<3?1e-4:1e-6;q[j]+=h;
            double r2[6];resid(q,al,r2);for(int k=0;k<6;++k)J[k][j]=(r2[k]-r[k])/h;
        }
        double nb[6],dx[6];for(int k=0;k<6;++k)nb[k]=-r[k];
        if(!solve6(J,nb,dx))return 1e9;
        for(int j=0;j<6;++j)p[j]+=dx[j];
    }
    resid(p,al,r);double m=0;for(int k=0;k<6;++k)m=std::max(m,std::fabs(r[k]));return m;
}
// Rod swivel at the two ends against home (deg): at the arm tip in the arm's frame, at the ball joint in the platform frame.
static void swivel(const double p[6],const double al[6],double tip[6],double ball[6]) {
    static bool init=false;static V3 rod0_arm[6],rod0_plat[6];
    auto arm_frame=[&](int k,double alpha,V3 v){const ActuatorDef& a=plat.actuators[k];
        // the arm's axes: along the arm (radial at alpha), the shaft axis, and their cross product
        const V3 u={std::cos(alpha)*std::cos(a.beta),std::cos(alpha)*std::sin(a.beta),std::sin(alpha)};
        const V3 s={-std::sin(a.beta),std::cos(a.beta),0};
        const V3 w={u.y*s.z-u.z*s.y,u.z*s.x-u.x*s.z,u.x*s.y-u.y*s.x};
        return V3{dot(v,u),dot(v,s),dot(v,w)};};
    auto plat_frame=[&](const double q[6],V3 v){double R[3][3];rot(q,R);return V3{R[0][0]*v.x+R[1][0]*v.y+R[2][0]*v.z,R[0][1]*v.x+R[1][1]*v.y+R[2][1]*v.z,R[0][2]*v.x+R[1][2]*v.y+R[2][2]*v.z};};
    if(!init) {
        const double z[6]={0,0,0,0,0,0};
        for(int k=0;k<6;++k){const V3 rod=sub(plat_joint(z,k),arm_tip(k,home_a[k]));rod0_arm[k]=arm_frame(k,home_a[k],rod);rod0_plat[k]=plat_frame(z,rod);}
        init=true;
    }
    for(int k=0;k<6;++k) {
        const V3 rod=sub(plat_joint(p,k),arm_tip(k,al[k]));
        const V3 ra=arm_frame(k,al[k],rod),rp=plat_frame(p,rod);
        auto ang=[](V3 a,V3 b){double c=dot(a,b)/(nrm(a)*nrm(b));c=c>1?1:c<-1?-1:c;return std::acos(c)*IK_RAD_TO_DEG;};
        tip[k]=ang(ra,rod0_arm[k]);ball[k]=ang(rp,rod0_plat[k]);
    }
}
struct Frame{uint32_t n,iv;double t;float pct[6];};
// Build 36: a live change (COM:CUELIVE tail) at a time from the first frame (s) or at a frame index (at_n > 0).
struct LiveEv{double t;uint32_t at_n;std::string tail;};
static std::string trim_tail(const char* c){std::string b(c);b.erase(b.find_last_not_of("\r\n ")+1);return b;}
int main(int argc,char** argv) {
    if(argc<2){std::printf("usage: r14-live6-sim CAP.log [options]\n");return 2;}
    CueTune ct;ct.preset=2;ct.gain=0.45f;ct.lim_pct=100;ct.in_lp_hz=0;ct.hz=100;
    PoseTune pt;
    r14m0::LiveParams lp;lp.limit=10500;lp.vmax=500000;lp.w20=3800;lp.acc=3800;lp.w100=0;lp.stale_ms=50;lp.max_s=240;lp.src=1;lp.axes=63;lp.div_max=0;
    int fk_every=1;const char* csv=nullptr;int32_t win=0;int gear=2;bool unbounded=false;
    std::vector<LiveEv> lev;cuelive::Env env;double cap_t0=-1;const char* cuecsv=nullptr;   // build 36
    // The capture's own settings first.
    std::vector<Frame> fr;
    {
        FILE* f=std::fopen(argv[1],"r");if(!f){std::printf("no capture\n");return 2;}
        char line[4096];
        while(std::fgets(line,sizeof(line),f)) {
            const char* tx=std::strstr(line," TX ");if(!tx)continue;
            const double ts=std::atof(line);
            const char* c;
            if((c=std::strstr(line,"COM:RAW "))) {
                long tok,id,iv,n,s[6];
                if(std::sscanf(c+8,"%ld %ld %ld %ld %ld %ld %ld %ld %ld %ld",&tok,&id,&iv,&n,&s[0],&s[1],&s[2],&s[3],&s[4],&s[5])!=10)continue;
                Frame x;x.n=uint32_t(n);x.iv=uint32_t(iv);x.t=ts;for(int i=0;i<6;++i)x.pct[i]=float(s[i])*1e-3f;fr.push_back(x);
                if(cap_t0<0)cap_t0=ts;
            } else if((c=std::strstr(line,"COM:CUELIVE "))) {
                // Build 36: at its log time (from the first frame; before the first frame: at the first frame).
                lev.push_back(LiveEv{cap_t0<0?0.0:ts-cap_t0,0,trim_tail(c+12)});
            } else if((c=std::strstr(line,"COM:CUEENV "))) {
                cuelive::EnvReq q;if(cuelive::parse_env(trim_tail(c+11).c_str(),q) && q.op!=cuelive::E_SAVE)cuelive::apply_env(env,q);
            } else if((c=std::strstr(line,"MCA:preset:"))) {
                const char* names[5]={"off","gentle","moderate","aggressive","race_pro"};
                for(int i=0;i<5;++i)if(!std::strncmp(c+11,names[i],std::strlen(names[i])))ct.preset=i;
            } else if((c=std::strstr(line,"COM:CUEAX "))) {
                // Build 35: as the board's request kind 12 (cue_what 4): one axis, or RESET.
                char b[256];std::snprintf(b,sizeof(b),"%s",c+10);b[std::strcspn(b,"\r\n")]=0;
                int a;int32_t g,l;
                if(!std::strcmp(b,"RESET"))ct.ax=CueAxes{};
                else if(cueax::parse_set(b,a,g,l)){ct.ax.gain_milli[a]=g;ct.ax.lp_mhz[a]=l;}
            } else if((c=std::strstr(line,"COM:CUE "))) {
                long g,l,lpf,hz=100;const int k=std::sscanf(c+8,"%ld %ld %ld %ld",&g,&l,&lpf,&hz);
                if(k>=3){ct.gain=float(g)/1000.0f;ct.lim_pct=l==100000?100.0f:float(l)/1000.0f;ct.in_lp_hz=float(lpf)*1e-3f;if(k==4)ct.hz=int(hz);}
            } else if((c=std::strstr(line,"COM:TUNE "))) {
                long v[15]={};const int k=std::sscanf(c+9,"%ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld",&v[0],&v[1],&v[2],&v[3],&v[4],&v[5],&v[6],&v[7],&v[8],&v[9],&v[10],&v[11],&v[12],&v[13],&v[14]);
                if(k>=8){pt.rate=int32_t(v[0]);pt.window=int32_t(v[1]);pt.lp_hz=float(v[2])*1e-3f;pt.lp_q=float(v[3])*1e-3f;pt.interp=v[4]!=0;pt.div=uint32_t(v[5]);
                    pt.slew_lin=float(v[6])*1e-3f;pt.slew_ang=float(v[7])*1e-6f;}
                if(k>=10){pt.lead=float(v[8])*1e-6f;pt.lead_tau=float(v[9])*1e-6f;}
                if(k>=11)pt.in_ms=int32_t(v[10]);
                if(k>=12)pt.out_ms=int32_t(v[11]);
                if(k>=13)pt.gap_ms=int32_t(v[12]);
                if(k>=14)pt.jump_lin=float(v[13])/1000.0f;
                if(k>=15)pt.jump_ang=float(v[14])/1000000.0f;
            } else if((c=std::strstr(line,"COM:STREAM LIVE "))) {
                const char* q=c+16;if(!std::strncmp(q,"DRY ",4))q+=4;
                long tok,src,v[7];
                if(std::sscanf(q,"%ld %ld %ld %ld %ld %ld %ld %ld %ld",&tok,&src,&v[0],&v[1],&v[2],&v[3],&v[4],&v[5],&v[6])==9){
                    lp.limit=int32_t(v[0]);lp.vmax=int32_t(v[1]);lp.w20=int32_t(v[2]);lp.acc=int32_t(v[3]);lp.w100=int32_t(v[4]);lp.stale_ms=int32_t(v[5]);}
            }
        }
        std::fclose(f);
    }
    for(int a=2;a<argc;++a) {
        std::string k=argv[a];
        auto nx=[&](){return std::atof(argv[++a]);};
        if(k=="--preset")ct.preset=int(nx());
        else if(k=="--gain")ct.gain=float(nx());
        else if(k=="--lim")ct.lim_pct=float(nx());
        else if(k=="--lp")ct.in_lp_hz=float(nx());
        else if(k=="--hz")ct.hz=int(nx());
        else if(k=="--rate")pt.rate=int32_t(nx());
        else if(k=="--window")pt.window=int32_t(nx());
        else if(k=="--div")pt.div=uint32_t(nx());
        else if(k=="--in-ms")pt.in_ms=int32_t(nx());
        else if(k=="--out-ms")pt.out_ms=int32_t(nx());
        else if(k=="--gap-ms")pt.gap_ms=int32_t(nx());
        else if(k=="--limit")lp.limit=int32_t(nx());
        else if(k=="--vmax")lp.vmax=int32_t(nx());
        else if(k=="--w20")lp.w20=int32_t(nx());
        else if(k=="--acc")lp.acc=int32_t(nx());
        else if(k=="--w100")lp.w100=int32_t(nx());
        else if(k=="--stale")lp.stale_ms=int32_t(nx());
        else if(k=="--div-max")lp.div_max=int32_t(nx());
        else if(k=="--fk-every")fk_every=std::max(1,int(nx()));
        else if(k=="--csv")csv=argv[++a];
        // Build 29: the run's pose window (COM:STREAM LIVE ... win; the COM:TUNE window stays <= 10500) and
        // COM:TILT k_surge_milli k_sway_milli lp_mhz rate_mdps max_mdeg hp_mhz (R14CueStage.h TiltTune).
        else if(k=="--win")win=int32_t(nx());
        else if(k=="--gear")gear=int(nx());
        else if(k=="--unbounded")unbounded=true;
        else if(k=="--css")lp.css=int(nx());
        else if(k=="--ax-reset")ct.ax=CueAxes{};
        else if(k=="--live" || k=="--live-n") {
            if(a+2>=argc){std::printf("%s needs a time (or index) and a COM:CUELIVE tail\n",k.c_str());return 2;}
            LiveEv e{0,0,argv[a+2]};if(k=="--live")e.t=std::atof(argv[a+1]); else e.at_n=uint32_t(std::atol(argv[a+1]));
            if(!e.tail.compare(0,12,"COM:CUELIVE "))e.tail=e.tail.substr(12);
            cuelive::Req q;if(!cuelive::parse(e.tail.c_str(),q)){std::printf("%s: not a COM:CUELIVE line: %s\n",k.c_str(),e.tail.c_str());return 3;}
            lev.push_back(e);a+=2;
        }
        else if(k=="--cuecsv")cuecsv=argv[++a];   // build 36: every forwarded cue pose (t, n, x y z mm, roll pitch yaw rad)
        else if(k=="--env") {
            if(a+1>=argc){std::printf("--env needs a COM:CUEENV tail\n");return 2;}
            std::string t=argv[++a];if(!t.compare(0,11,"COM:CUEENV "))t=t.substr(11);
            cuelive::EnvReq q;if(!cuelive::parse_env(t.c_str(),q) || q.op==cuelive::E_SAVE || !cuelive::apply_env(env,q)){std::printf("--env refused: %s\n",t.c_str());return 3;}
        }
        else if(k=="--ax") {
            if(a+3>=argc){std::printf("--ax needs AXIS GAIN_MILLI LP_MHZ\n");return 2;}
            std::string b=std::string(argv[a+1])+" "+argv[a+2]+" "+argv[a+3];a+=3;
            int ax;int32_t g,l;
            if(!cueax::parse_set(b.c_str(),ax,g,l)){std::printf("--ax out of bounds: %s\n",b.c_str());return 3;}
            ct.ax.gain_milli[ax]=g;ct.ax.lp_mhz[ax]=l;
        }
        else if(k=="--tilt") {
            TiltTune& t=ct.tilt;t.on=true;t.k_surge=float(nx())/1000.0f;t.k_sway=float(nx())/1000.0f;t.lp_hz=float(nx())/1000.0f;
            t.rate_dps=float(nx())/1000.0f;t.max_deg=float(nx())/1000.0f;t.hp_hz=float(nx())/1000.0f;
        }
        else {std::printf("unknown option %s\n",k.c_str());return 2;}
    }
    if(!ct.valid()){std::printf("cue tune not valid: preset %d gain %f lim %f lp %f hz %d\n",ct.preset,double(ct.gain),double(ct.lim_pct),double(ct.in_lp_hz),ct.hz);return 3;}
    if(!r14gear::valid(gear)){std::printf("gear %d not supported\n",gear);return 3;}
    r14gear::slot().store(gear);
    if(!pt.valid() && !unbounded){std::printf("pose tune not valid\n");return 3;}
    lp.win=win;
    if(win)pt.window=win;   // build 29: as the board's LiveSetup (live_win)
    if(const char* w=r14m0::live_refusal(lp)){if(!unbounded){std::printf("LIVE params refused: %s\n",w);return 3;}std::printf("UNBOUNDED: the board would refuse these LIVE params (%s)\n",w);}
    if(fr.size()<10){std::printf("no COM:RAW in the capture\n");return 2;}
    initDefaultStewartConfig(&geo);geo.virtual_gear=float(gear);computeStepsPerDegree(&geo);
    buildPlatformFromConfig(&geo,&plat);
    {const float z[6]={0,0,0,0,0,0};calculateAllServoAngles(z,&geo,home_a);}
    AxisScaleConfig sc;computeAxisScalesFromGeometry(&sc,&geo,0.90f);float scale[6];for(int i=0;i<6;++i)scale[i]=sc.scale[i];
    CueStage cue;cue.start(ct,scale,pt.gap_ms);
    // Build 36: every live change is taken at the first frame it is due by; changes due together in the order given.
    const cuelive::Arm larm=cuelive::arm_of(ct);cuelive::Want lwant=cuelive::want_of(larm);
    std::vector<bool> lev_done(lev.size(),false);
    struct Seg{double t0;int32_t lag=0,spread=0;int64_t d1=0,d2=0;float cue_d1=0;uint32_t evals=0;std::string what;uint32_t j0=0,g0=0;};
    std::vector<Seg> segs;segs.push_back(Seg{0.0});segs.back().what="arm";
    int32_t gprev[6]={},gd1[6]={};int gn=0;float cprev[6]={};bool chave=false;
    PoseStage st;PoseInput in;const int32_t zero[6]={};st.start(pt,zero,63);
    r14m0::LiveGen6 gen;gen.start(lp,0);
    FILE* o=csv?std::fopen(csv,"w"):nullptr;
    FILE* oc=cuecsv?std::fopen(cuecsv,"w"):nullptr;
    if(oc)std::fprintf(oc,"t_s,n,x,y,z,roll,pitch,yaw,gain_milli\n");
    if(o)std::fprintf(o,"t_s,g0,g1,g2,g3,g4,g5,p0,p1,p2,p3,p4,p5,emax,spread,fk_res_mm,dpos_mm,dang_deg,tip_max,ball_max\n");
    const double T0=fr[0].t;
    std::vector<int32_t> spreads;spreads.reserve(200000);
    int64_t P[6]={},T[6]={};int32_t goal[6]={};float goal_pose[6]={};bool have=false;
    double fk_max=0,dpos_max=0,dang_max=0,tip_reached=0,ball_reached=0,tip_goal=0,ball_goal=0,fk_goal_max=0;
    long fk_n=0,fk_bad=0,blocks=0,clip=0,limited=0;int32_t emax_all=0,spread_max=0;long over[4]={0,0,0,0};const int32_t ovt[4]={250,500,1000,2000};
    uint64_t n500=0;long n500_k[7]={};
    int32_t blk_max[6]={},w20_max[6]={};std::vector<std::array<int32_t,6>> ring(40);size_t ri=0;int32_t w20_sum[6]={};
    double pose_prev[6]={0,0,0,0,0,0};
    size_t k=0;uint32_t tick=0;
    int64_t div_end_us=-1,first_clip_us=-1;
    const int64_t t_end=int64_t((fr.back().t-T0)*1e6)+1000000;
    for(int64_t now=0;now<t_end;now+=500,++tick) {
        // Frames that arrive by now, in order (each at its capture time), through the cue stage.
        while(k<fr.size() && int64_t((fr[k].t-T0)*1e6)<=now) {
            float pose[6];
            const int64_t at=int64_t((fr[k].t-T0)*1e6);
            for(size_t e=0;e<lev.size();++e) {
                // Build 36: a live change due by this frame, as the pose task takes the console's slot.
                if(lev_done[e])continue;
                const bool due=lev[e].at_n?fr[k].n>=lev[e].at_n:fr[k].t-T0>=lev[e].t;
                if(!due)continue;
                lev_done[e]=true;
                cuelive::Req q;cuelive::Want nw;const char* why=cuelive::parse(lev[e].tail.c_str(),q)?cuelive::refusal(env,larm,lwant,q,nw):"BAD";
                std::printf("live t=%.3f n=%u COM:CUELIVE %s -> %s%s\n",fr[k].t-T0,fr[k].n,lev[e].tail.c_str(),why?"refused ":"ok",why?why:"");
                if(!why){lwant=nw;cue.live_set(nw.v);segs.push_back(Seg{fr[k].t-T0});segs.back().what=lev[e].tail;segs.back().j0=st.jumps;segs.back().g0=st.gaps;}
            }
            if(cue.feed(fr[k].n,fr[k].pct,at,pose) && cue.got==CueStage::FORWARD) {
                if(chave)for(int i=0;i<6;++i){const float d=std::fabs(pose[i]-cprev[i])*(i<3?1.0f:1000.0f);if(d>segs.back().cue_d1)segs.back().cue_d1=d;}   // mm, mrad
                std::memcpy(cprev,pose,sizeof(cprev));chave=true;
                if(oc)std::fprintf(oc,"%.4f,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d\n",double(at)*1e-6,fr[k].n,pose[0],pose[1],pose[2],pose[3],pose[4],pose[5],cue.live_now().gain_milli);
                for(int i=0;i<6;++i){in.from[i]=st.u[i];in.in[i]=pose[i];}
                in.t0=at;in.dur=int64_t(fr[k].iv)*1000;++in.seq;cue.forwarded(at);
            }
            ++k;
        }
        // The pose task: an evaluation every div ticks; its six counts are one put6.
        if(tick%st.tune.div==0) {
            st.evaluate(in,now,ik,63);
            if(st.limited)++limited;
            if((st.clamped || st.limited) && first_clip_us<0)first_clip_us=now;
            if(st.clamped || st.limited)++clip;
            for(int i=0;i<6;++i)goal[i]=st.want[i];
            {   // build 36: the goal's change and second difference per evaluation (continuity)
                Seg& g=segs.back();++g.evals;
                for(int i=0;i<6;++i) {
                    const int32_t d1=goal[i]-gprev[i];
                    if(gn>=1){const int64_t m=std::llabs(int64_t(d1));if(m>g.d1)g.d1=m;}
                    if(gn>=2){const int64_t m=std::llabs(int64_t(d1)-gd1[i]);if(m>g.d2)g.d2=m;}
                    gd1[i]=d1;gprev[i]=goal[i];
                }
                ++gn;
            }
            for(int i=0;i<6;++i)goal_pose[i]=st.u[i];
            gen.put6(goal,now);have=true;
        }
        // One block of the generator (every 500 us tick is one block).
        int64_t tgt[6];gen.step(tgt,P,now);
        if(gen.div_end && div_end_us<0)div_end_us=now;
        int fast=0;
        for(int i=0;i<6;++i) {
            const int64_t d=tgt[i]-P[i];if(d>=250 || d<=-250)++fast;P[i]=tgt[i];
            blk_max[i]=std::max(blk_max[i],int32_t(d<0?-d:d));
            w20_sum[i]+=int32_t(d)-ring[ri][i];ring[ri][i]=int32_t(d);
            w20_max[i]=std::max(w20_max[i],std::abs(w20_sum[i]));
        }
        ri=(ri+1)%ring.size();
        ++n500_k[fast];if(fast)++n500;
        ++blocks;
        if(!have)continue;
        int32_t emx=0,emn=INT32_MAX;
        for(int i=0;i<6;++i){const int32_t e=int32_t(std::llabs(int64_t(goal[i])-P[i]));emx=std::max(emx,e);emn=std::min(emn,e);}
        const int32_t spread=emx-emn;spreads.push_back(spread);
        emax_all=std::max(emax_all,emx);spread_max=std::max(spread_max,spread);
        segs.back().lag=std::max(segs.back().lag,emx);segs.back().spread=std::max(segs.back().spread,spread);   // build 36
        for(int j=0;j<4;++j)if(spread>ovt[j])++over[j];
        double res=0,dpos=0,dang=0,tipm=0,ballm=0;
        if(blocks%fk_every==0) {
            // FK of the reached set from the pose of the goal set.
            double al[6],p[6],tip[6],ball[6];
            for(int i=0;i<6;++i)al[i]=alpha_of(i,double(P[i]));
            for(int i=0;i<6;++i)p[i]=goal_pose[i];
            res=fk(al,p);
            ++fk_n;if(!(res<0.01))++fk_bad;
            fk_max=std::max(fk_max,res);
            for(int i=0;i<3;++i)dpos=std::max(dpos,std::fabs(p[i]-goal_pose[i]));
            for(int i=3;i<6;++i)dang=std::max(dang,std::fabs(p[i]-goal_pose[i])*IK_RAD_TO_DEG);
            dpos_max=std::max(dpos_max,dpos);dang_max=std::max(dang_max,dang);
            swivel(p,al,tip,ball);
            for(int i=0;i<6;++i){tipm=std::max(tipm,tip[i]);ballm=std::max(ballm,ball[i]);}
            tip_reached=std::max(tip_reached,tipm);ball_reached=std::max(ball_reached,ballm);
            // The goal set itself (the IK's own pose): the FK closes on it (a check of this code) and its swivels.
            double ag[6],pg[6],tg[6],bg[6];
            for(int i=0;i<6;++i){ag[i]=alpha_of(i,double(goal[i]));pg[i]=goal_pose[i];}
            const double rg=fk(ag,pg);fk_goal_max=std::max(fk_goal_max,rg);
            swivel(pg,ag,tg,bg);
            for(int i=0;i<6;++i){tip_goal=std::max(tip_goal,tg[i]);ball_goal=std::max(ball_goal,bg[i]);}
        }
        if(o && blocks%20==0) {
            std::fprintf(o,"%.4f",double(now)*1e-6);
            for(int i=0;i<6;++i)std::fprintf(o,",%d",goal[i]);
            for(int i=0;i<6;++i)std::fprintf(o,",%lld",(long long)P[i]);
            std::fprintf(o,",%d,%d,%.5f,%.4f,%.4f,%.3f,%.3f\n",emx,spread,res,dpos,dang,tipm,ballm);
        }
        (void)pose_prev;(void)T;
    }
    if(o)std::fclose(o);
    if(oc)std::fclose(oc);
    std::vector<int32_t> s2=spreads;std::sort(s2.begin(),s2.end());
    auto pct=[&](double q){return s2.empty()?0:s2[size_t(q*double(s2.size()-1))];};
    std::printf("capture %s: %zu COM:RAW over %.1f s; cue preset %d gain %.3f; tune rate %ld window %ld div %u; LIVE limit %ld vmax %ld w20 %ld acc %ld w100 %ld stale %ld\n",
        argv[1],fr.size(),fr.back().t-T0,ct.preset,double(ct.gain),(long)pt.rate,(long)pt.window,unsigned(pt.div),(long)lp.limit,(long)lp.vmax,(long)lp.w20,(long)lp.acc,(long)lp.w100,(long)lp.stale_ms);
    std::printf("blocks %ld; pose stage clamped/limited evaluations %ld (IK limit %ld): a board run ends CUE_CLIP at the first%s\n",blocks,clip,limited,
        first_clip_us<0?"":(" (at "+std::to_string(double(first_clip_us)*1e-6)+" s)").c_str());
    std::printf("tilt %s; pose window %ld (win %ld)\n",ct.tilt.on?"on":"off",(long)pt.window,(long)win);
    std::printf("cue axes (build 35, COM:CUEAX): %s; gain_milli %ld %ld %ld %ld %ld %ld; eff_lp_mhz %ld %ld %ld %ld %ld %ld\n",
        ct.ax.is_default()?"default":"set",(long)ct.ax.gain_milli[0],(long)ct.ax.gain_milli[1],(long)ct.ax.gain_milli[2],(long)ct.ax.gain_milli[3],
        (long)ct.ax.gain_milli[4],(long)ct.ax.gain_milli[5],lroundf(ct.ax.lp_hz(0,ct.in_lp_hz)*1000),lroundf(ct.ax.lp_hz(1,ct.in_lp_hz)*1000),
        lroundf(ct.ax.lp_hz(2,ct.in_lp_hz)*1000),lroundf(ct.ax.lp_hz(3,ct.in_lp_hz)*1000),lroundf(ct.ax.lp_hz(4,ct.in_lp_hz)*1000),
        lroundf(ct.ax.lp_hz(5,ct.in_lp_hz)*1000));
    {int32_t m=0;for(int i=0;i<6;++i){m=std::max(m,gen.sh[i].peak_hi);m=std::max(m,-gen.sh[i].peak_lo);}
     std::printf("largest arm count reached %d = %.2f deg of arm\n",m,double(m)/double(geo.steps_per_degree));}
    std::printf("legs: peak counts hi %d %d %d %d %d %d lo %d %d %d %d %d %d; n500 per lane %u %u %u %u %u %u\n",
        gen.sh[0].peak_hi,gen.sh[1].peak_hi,gen.sh[2].peak_hi,gen.sh[3].peak_hi,gen.sh[4].peak_hi,gen.sh[5].peak_hi,
        gen.sh[0].peak_lo,gen.sh[1].peak_lo,gen.sh[2].peak_lo,gen.sh[3].peak_lo,gen.sh[4].peak_lo,gen.sh[5].peak_lo,
        gen.sh[0].n500,gen.sh[1].n500,gen.sh[2].n500,gen.sh[3].n500,gen.sh[4].n500,gen.sh[5].n500);
    std::printf("blocks with k lanes at 500k at once (k=0..6): %ld %ld %ld %ld %ld %ld %ld\n",n500_k[0],n500_k[1],n500_k[2],n500_k[3],n500_k[4],n500_k[5],n500_k[6]);
    {
        const double spd=double(geo.steps_per_degree);
        std::printf("gear %d: %.4f pulses a degree of the arm; LIVE limit %ld = %.2f deg\n",gear,spd,(long)lp.limit,double(lp.limit)/spd);
        std::printf("lane top block rate pps:");for(int i=0;i<6;++i)std::printf(" %ld",long(blk_max[i])*2000L);std::printf("\n");
        std::printf("lane top block rate arm deg/s:");for(int i=0;i<6;++i)std::printf(" %.1f",double(blk_max[i])*2000.0/spd);std::printf("\n");
        std::printf("lane top 20 ms net pulses:");for(int i=0;i<6;++i)std::printf(" %d",w20_max[i]);std::printf(" (= sustained arm deg/s:");
        for(int i=0;i<6;++i)std::printf(" %.1f",double(w20_max[i])*50.0/spd);std::printf(")\n");
    }
    std::printf("max |goal - P| over legs and blocks: %d pulses (%.2f deg of arm)\n",emax_all,double(emax_all)/double(geo.steps_per_degree));
    std::printf("spread (max e - min e): max %d p50 %d p99 %d p99.9 %d; blocks over 250/500/1000/2000: %ld %ld %ld %ld of %zu\n",
        spread_max,pct(0.5),pct(0.99),pct(0.999),over[0],over[1],over[2],over[3],spreads.size());
    std::printf("generator: div_peak %d (as LiveGen6 judges it, fresh blocks only), hits rate %u acc %u win %u w100 %u clamp %u (lane max)\n",gen.div_peak,
        std::max({gen.sh[0].hit_rate,gen.sh[1].hit_rate,gen.sh[2].hit_rate,gen.sh[3].hit_rate,gen.sh[4].hit_rate,gen.sh[5].hit_rate}),
        std::max({gen.sh[0].hit_acc,gen.sh[1].hit_acc,gen.sh[2].hit_acc,gen.sh[3].hit_acc,gen.sh[4].hit_acc,gen.sh[5].hit_acc}),
        std::max({gen.sh[0].hit_win,gen.sh[1].hit_win,gen.sh[2].hit_win,gen.sh[3].hit_win,gen.sh[4].hit_win,gen.sh[5].hit_win}),
        std::max({gen.sh[0].hit_w100,gen.sh[1].hit_w100,gen.sh[2].hit_w100,gen.sh[3].hit_w100,gen.sh[4].hit_w100,gen.sh[5].hit_w100}),
        std::max({gen.sh[0].hit_clamp,gen.sh[1].hit_clamp,gen.sh[2].hit_clamp,gen.sh[3].hit_clamp,gen.sh[4].hit_clamp,gen.sh[5].hit_clamp}));
    std::printf("css %d: blocks %u scaled %u hold %u forced %u smallest scale %d permille\n",int(lp.css),gen.css_blocks,gen.css_scaled,gen.css_hold,gen.css_forced,gen.css_min_pm());
    std::printf("divergence ceiling %d: %s\n",lp.div_max,div_end_us<0?"never passed":("passed at "+std::to_string(double(div_end_us)*1e-6)+" s of the run: all six hold from there, a board run ends LIVE_DIVERGENCE").c_str());
    std::printf("FK of the reached sets (%ld checked): rod residual max %.6f mm, not closed (>0.01 mm) %ld; pose off the goal pose max %.3f mm %.3f deg\n",
        fk_n,fk_max,fk_bad,dpos_max,dang_max);
    std::printf("FK check of the goal sets (IK's own poses): residual max %.6f mm\n",fk_goal_max);
    std::printf("rod swivel from home, max over legs: arm tip reached %.2f deg (goal poses %.2f), ball joint reached %.2f deg (goal poses %.2f)\n",
        tip_reached,tip_goal,ball_reached,ball_goal);
    {   // Build 36: the live segments (between applied changes) and the cue stage's live values at the end.
        const double spd=double(geo.steps_per_degree);
        for(size_t i=0;i<segs.size();++i) {
            const double t1=i+1<segs.size()?segs[i+1].t0:fr.back().t-T0;
            const uint32_t j1=i+1<segs.size()?segs[i+1].j0:st.jumps,g1=i+1<segs.size()?segs[i+1].g0:st.gaps;
            std::printf("live segment %zu t %.3f..%.3f (%s): lag max %d (%.2f deg) spread max %d; goal per evaluation: step max %lld d2 max %lld pulses; cue pose step max %.3f mm/mrad; evals %u; pose stage jumps %u gaps %u\n",
                i,segs[i].t0,t1,segs[i].what.c_str(),segs[i].lag,double(segs[i].lag)/spd,segs[i].spread,(long long)segs[i].d1,(long long)segs[i].d2,double(segs[i].cue_d1),segs[i].evals,
                j1-segs[i].j0,g1-segs[i].g0);
        }
        const CueLiveValues n=cue.live_now();
        std::printf("live cue stage: on %d sets %u slewing %d gain_milli %d lim_mpct %d ax_gain_milli %d %d %d %d %d %d eff_lp_mhz %d %d %d %d %d %d tilt_k_milli %d %d; envelope %s\n",
            cue.live_on?1:0,cue.live_sets,cue.live_slewing()?1:0,n.gain_milli,n.lim_mpct,n.ax_gain_milli[0],n.ax_gain_milli[1],n.ax_gain_milli[2],n.ax_gain_milli[3],
            n.ax_gain_milli[4],n.ax_gain_milli[5],n.ax_lp_mhz[0],n.ax_lp_mhz[1],n.ax_lp_mhz[2],n.ax_lp_mhz[3],n.ax_lp_mhz[4],n.ax_lp_mhz[5],n.k_surge_milli,n.k_sway_milli,
            env.set?"set":"none");
    }
    return 0;
}
