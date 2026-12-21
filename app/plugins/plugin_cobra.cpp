// Cobra 27 telemetry. This receiver has no motor, serial, or controller interface.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <windows.h>
#include <atomic>
#include <thread>
#include <mutex>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <cstdio>
#include "plugin_api.h"
#ifdef COBRA_MONITOR
#include "cobra_monitor.h"
#endif
#ifdef COBRA_SIL_FIXTURE
#include "MotionCueing.h"
#include "cJSON.h"
#endif
namespace {
using U=unsigned long long;
struct Row { U seq,stamp; double d[51]; };
struct Packet { U magic,epoch,hz; Row row; };
struct Page { U magic,epoch,hz,mode,published,frequency,paused,pid; Row rows[4096]; };
static_assert(sizeof(Row)==424&&sizeof(Packet)==448&&offsetof(Page,rows)==64);
U now(){ LARGE_INTEGER q; QueryPerformanceCounter(&q);return q.QuadPart; }
U frequency(){ LARGE_INTEGER q; QueryPerformanceFrequency(&q);return q.QuadPart; }
U acquire(const U& v){ U n=*reinterpret_cast<const volatile U*>(&v);MemoryBarrier();return n; }
std::atomic<bool> running{false};
std::atomic<int> selected{0};
std::mutex lock;
std::thread worker;
// The event is a wake hint. Commit sequence and epoch still own delivery.
// A legacy publisher or an unavailable event keeps the original timed poll.
struct Notice {
    HANDLE handle=nullptr;
    U epoch=0;
    ~Notice(){if(handle)CloseHandle(handle);}
    void attach(U e){
        if(epoch==e)return;
        if(handle)CloseHandle(handle);
        epoch=e;
        wchar_t name[96]{};
#ifdef COBRA_MONITOR
        constexpr int reader=0;
#else
        constexpr int reader=1;
#endif
        swprintf_s(name,L"Local\\CobraReady162_%llu_%d",e,reader);
        handle=OpenEventW(SYNCHRONIZE,FALSE,name);
    }
};
#ifdef COBRA_MONITOR
// Low-overhead diagnostics in an isolated documentation session only.
// Flushed after join, never in the receiver loop.
struct Timing {U seq,stamp,awake,copied,received,finished,signaled,backlog;};
Timing timing[60000];
size_t samples=0;
bool record=false;
#endif
struct Feed {
    U epoch=0,rate=0,last=0,tick=0,count=0,miss=0,old=0,bad=0,frames=0,stamp=0,first=0,received=0,resets=0;
    double sum=0,peak=0;
#ifdef COBRA_MONITOR
    U us[2049]{},over=0,batches=0,wakes=0;
    double percentile(U rank)const{
        if(!count)return 0.;
        U n=0;
        for(int i=0;i<=2048;++i){
            n+=us[i];
            if(n*1000>=rank*count)return i==2048?-1.:i*2.;
        }
        return -1.;
    }
#endif
    float axes[6]{};
#ifdef COBRA_MONITOR
    CobraCue preview;
#endif
#ifdef COBRA_SIL_FIXTURE
    U processed=0;
    MotionCueingConfig mca{};
    float output[6]{};
    FILE* stream=nullptr;
#endif
    void take(U id,U hz,const Row& r){
        const U t=now(),f=frequency();
        if(!id||!r.seq||!(hz==100||hz==250||hz==500||hz==1000)||r.stamp>t||t-r.stamp>f/2){++bad;return;}
        for(double x:r.d)if(!std::isfinite(x)){++bad;return;}
        if(r.d[0]<1||r.d[0]>1e12||r.d[0]!=std::floor(r.d[0])){++bad;return;}
        if(epoch!=id){
            if(epoch&&id<epoch){++old;return;}
            epoch=id;rate=hz;last=0;stamp=0;tick=0;
        }
        if(hz!=rate||r.seq<=last||r.stamp<stamp){++old;return;}
        const bool discontinuity=r.seq!=last+1||U(r.d[0])!=tick+1000/hz||!stamp||r.stamp-stamp>f/5;
        if(discontinuity)++resets;
        miss+=r.seq-last-1;
        last=r.seq;stamp=r.stamp;tick=U(r.d[0]);received=t;
        if(!count)first=t;
        ++count;
        double delay=1000.*double(t-stamp)/f;
        sum+=delay;peak=(std::max)(peak,delay);
#ifdef COBRA_MONITOR
        ++us[(std::min)(U(2048),U(std::ceil(delay*500.)))];
        if(delay>=1.)++over;
#endif
        // Input convention: body accelerations and angular velocities.
        // +/-2 g or +/- pi rad/s reaches full scale. Never send a platform pose.
        for(int i=0;i<6;++i)axes[i]=float(100.*std::clamp(r.d[i<3?20+i:23+i]/(i<3?19.6133:3.141592653589793),-1.,1.));
#ifdef COBRA_SIL_FIXTURE
        if(discontinuity||!processed){
            initMotionCueing(&mca,float(hz));
            setMotionCueingPreset(&mca,MCA_RACE_PRO);
        }
        float raw[6]{};
        processMotionCueing(&mca,axes,raw);
        mcaApplyOutputStage(&mca,raw,output);
        for(float x:output)if(!std::isfinite(x)){++bad;return;}
        ++processed;
        if(stream)fwrite(&r,sizeof(r),1,stream);
#elif defined(COBRA_MONITOR)
        if(!preview.step(unsigned(hz),discontinuity,axes))++bad;
#endif
    }
    void snapshot(float* out){
        ++frames;
        if(stamp&&now()-stamp<frequency()/10)memcpy(out,axes,sizeof(axes));
        else memset(out,0,sizeof(axes));
    }
};
Feed bus[2];
bool udpReady=false;
void receive(){
    WSADATA w{};
    bool ok=WSAStartup(MAKEWORD(2,2),&w)==0;
    SOCKET s=ok?socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP):INVALID_SOCKET;
    if(s!=INVALID_SOCKET){
        sockaddr_in a{};a.sin_family=AF_INET;a.sin_addr.s_addr=htonl(INADDR_LOOPBACK);a.sin_port=htons(47727);
        u_long nonblock=1;int size=1<<20;
        setsockopt(s,SOL_SOCKET,SO_RCVBUF,(const char*)&size,sizeof(size));
        if(bind(s,(sockaddr*)&a,sizeof(a))||ioctlsocket(s,FIONBIO,&nonblock)){closesocket(s);s=INVALID_SOCKET;}
    }
    {std::lock_guard<std::mutex> hold(lock);udpReady=s!=INVALID_SOCKET;}
    HANDLE file=nullptr;const Page* p=nullptr;
    U epoch=0,next=1;
    Notice notice;
    bool signaled=false;
    while(running){
        const U awake=now();
        bool more=false;
        if(!p){
            file=OpenFileMappingW(FILE_MAP_READ,FALSE,L"Local\\CobraPhysics150");
            if(file)p=(const Page*)MapViewOfFile(file,FILE_MAP_READ,0,0,sizeof(Page));
            if(file&&!p){CloseHandle(file);file=nullptr;}
        }
        if(p&&acquire(p->magic)==15001&&(acquire(p->mode)&1)){
            const U e=acquire(p->epoch),hz=acquire(p->hz),end=acquire(p->published);
            if(epoch!=e){epoch=e;next=1;notice.attach(e);}
            if(end>=next+4096)next=end-4095;
            for(unsigned k=0;next<=end&&k<512;++k){
                const auto& src=p->rows[(next-1)%4096];
                if(acquire(src.seq)!=next)break;
                Row r=src;
                MemoryBarrier();
                if(acquire(src.seq)!=next||acquire(p->epoch)!=e||acquire(p->magic)!=15001)break;
                const U copied=now();
                std::lock_guard<std::mutex> hold(lock);
                bus[0].take(e,hz,r);
#ifdef COBRA_MONITOR
                if(!k){
                    ++bus[0].batches;
                    if(signaled)++bus[0].wakes;
                }
                if(record&&samples<60000)timing[samples++]={r.seq,r.stamp,awake,copied,bus[0].received,now(),U(signaled),end-next};
#endif
                ++next;
                more=k==511&&next<=end;
            }
        }
        if(s!=INVALID_SOCKET)for(int i=0;i<512;++i){
            Packet pkt{};
            int n=recv(s,(char*)&pkt,sizeof(pkt),0);
            if(n<0)break;
            std::lock_guard<std::mutex> hold(lock);
            if(n==sizeof(pkt)&&pkt.magic==15001)bus[1].take(pkt.epoch,pkt.hz,pkt.row);
            else ++bus[1].bad;
        }
        signaled=false;
        if(more)continue;
        if(notice.handle){
            // A short watchdog keeps UDP, shutdown and a lost wake bounded.
            const DWORD result=WaitForSingleObject(notice.handle,1);
            if(result==WAIT_OBJECT_0){signaled=true;continue;}
            if(result==WAIT_TIMEOUT)continue;
            CloseHandle(notice.handle);notice.handle=nullptr;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if(p)UnmapViewOfFile(p);
    if(file)CloseHandle(file);
    if(s!=INVALID_SOCKET)closesocket(s);
    if(ok)WSACleanup();
}
#ifdef COBRA_MONITOR
int previewId=-1;
char profile[64]{};
}
const char* StartCobraPreview(int entity){
    if(running)return "Stop the current preview first";
    if(g_app.motion_started||g_app.plugin_mgr.activeIndex()>=0)return "Stop motion and the live plugin first";
    if(entity < -1)return "Invalid entity";
    for(const auto& e:g_app.entities){
        if(!e.enabled||e.type!=EntityType::SIL||(entity!=-1&&e.id!=entity))continue;
        for(auto& b:bus){
            b=Feed{};
            b.preview.cfg=e.config;
        }
        samples=0;
        char docs[8]{},trace[8]{};
        record=GetEnvironmentVariableA("STEWART_DOCUMENTATION_MODE",docs,sizeof(docs))==1&&docs[0]=='1'&&
               GetEnvironmentVariableA("STEWART_COBRA_TIMING",trace,sizeof(trace))==1&&trace[0]=='1';
        previewId=e.id;
        snprintf(profile,sizeof(profile),"%s",e.name);
        udpReady=false;
        running=true;
        try {worker=std::thread(receive);}
        catch(...){running=false;return "Cannot start the receiver";}
        return nullptr;
    }
    return "Select an enabled software entity";
}
void StopCobraPreview(){
    running=false;
    if(worker.joinable())worker.join();
    if(record&&samples){
        if(auto* f=fopen("cobra-timing.bin","wbx")){
            fwrite(timing,sizeof(Timing),samples,f);fclose(f);
        }
    }
    record=false;
    udpReady=false;
}
#else
const StewartParamDef param={"transport","Transport","Local input",STEWART_PARAM_ENUM,0,0,1,"Shared memory\0UDP 47727\0"};
const StewartPluginInfo info={STEWART_PLUGIN_API_VERSION,"Cobra 27","Cobra Lab","1.0","Local telemetry. Body acceleration and angular velocity.",1000,6,{},1,&param};
}
extern "C" {
STEWART_EXPORT const StewartPluginInfo* stewart_plugin_info(){return &info;}
STEWART_EXPORT int stewart_plugin_init(float){
    if(running.exchange(true))return -1;
    bus[0]=Feed{};bus[1]=Feed{};
#ifdef COBRA_SIL_FIXTURE
    bus[0].stream=fopen("memory.bin","wb");
    bus[1].stream=fopen("udp.bin","wb");
#endif
    worker=std::thread(receive);return 0;
}
STEWART_EXPORT void stewart_plugin_shutdown(){
    running=false;
    if(worker.joinable())worker.join();
#ifdef COBRA_SIL_FIXTURE
    for(auto& b:bus)if(b.stream){fclose(b.stream);b.stream=nullptr;}
#endif
}
STEWART_EXPORT void stewart_plugin_set_param(const char* name,float value){
    if(name&&!strcmp(name,"transport")&&(value==0||value==1))selected=int(value);
}
STEWART_EXPORT int stewart_plugin_process(StewartPluginContext* ctx){
    std::lock_guard<std::mutex> hold(lock);bus[selected.load()].snapshot(ctx->output);return 0;
}
}
#endif
#if defined(COBRA_SIL_FIXTURE) || defined(COBRA_MONITOR)
// The isolated test build runs two independent copies of the software cueing
// algorithm. Neither is connected to the active source selector or HIL.
cJSON* CobraReport(){
    std::lock_guard<std::mutex> hold(lock);
    auto out=cJSON_CreateObject();
    cJSON_AddBoolToObject(out,"udp_bound",udpReady);
#ifdef COBRA_MONITOR
    cJSON_AddBoolToObject(out,"monitor_running",running);
    cJSON_AddBoolToObject(out,"physical_output",false);
    cJSON_AddNumberToObject(out,"entity",previewId);
    cJSON_AddStringToObject(out,"profile",profile);
    cJSON_AddBoolToObject(out,"mca_enabled",bus[0].preview.cfg.mca.enabled);
    cJSON_AddBoolToObject(out,"input_filter_enabled",bus[0].preview.cfg.input_filter.enabled);
#else
    cJSON_AddBoolToObject(out,"fixture_running",running);
#endif
    for(int i=0;i<2;++i){
        const auto& b=bus[i];auto o=cJSON_AddObjectToObject(out,i?"udp":"memory");
#ifdef COBRA_MONITOR
        // 2 us upper bin edges. -1 means the percentile exceeded 4094 us.
        cJSON_AddNumberToObject(o,"p50_us",b.percentile(500));
        cJSON_AddNumberToObject(o,"p99_us",b.percentile(990));
        cJSON_AddNumberToObject(o,"p999_us",b.percentile(999));
        cJSON_AddNumberToObject(o,"at_least_1ms",double(b.over));
        cJSON_AddNumberToObject(o,"event_batches",double(b.wakes));
        cJSON_AddNumberToObject(o,"batches",double(b.batches));
        const auto& cue=b.preview;
        char sig[20]{};
        snprintf(sig,sizeof(sig),"%016llx",cue.signature);
        cJSON_AddStringToObject(o,"signature",sig);
        cJSON_AddNumberToObject(o,"processed",double(cue.processed));
        cJSON_AddNumberToObject(o,"changed",double(cue.changed));
        cJSON_AddNumberToObject(o,"limited",double(cue.limited));
        cJSON_AddNumberToObject(o,"peak_pct",cue.peak);
        cJSON_AddNumberToObject(o,"filter_hz",cue.cfg.mca.sample_rate);
        cJSON_AddItemToObject(o,"last_cue",cJSON_CreateFloatArray(cue.pct,6));
        cJSON_AddItemToObject(o,"last_angles_rad",cJSON_CreateFloatArray(cue.angles,6));
        cJSON_AddBoolToObject(o,"fresh",running&&b.stamp&&now()-b.stamp<frequency()/10);
#else
        if(b.stream)fflush(b.stream);
        cJSON_AddNumberToObject(o,"processed",double(b.processed));
        cJSON_AddItemToObject(o,"last_cue",cJSON_CreateFloatArray(b.output,6));
#endif
        cJSON_AddNumberToObject(o,"count",double(b.count));
        cJSON_AddNumberToObject(o,"rate_hz",double(b.rate));
        cJSON_AddNumberToObject(o,"missing",double(b.miss));
        cJSON_AddNumberToObject(o,"invalid",double(b.bad));
        cJSON_AddNumberToObject(o,"reordered",double(b.old));
        cJSON_AddNumberToObject(o,"resets",double(b.resets));
        cJSON_AddNumberToObject(o,"tick",double(b.tick));
        cJSON_AddNumberToObject(o,"mean_ms",b.count?b.sum/b.count:0.);
        cJSON_AddNumberToObject(o,"max_ms",b.peak);
        cJSON_AddNumberToObject(o,"last_age_ms",b.stamp?1000.*double(now()-b.stamp)/frequency():-1.);
        cJSON_AddItemToObject(o,"last_axes",cJSON_CreateFloatArray(b.axes,6));
    }
    return out;
}
#endif
