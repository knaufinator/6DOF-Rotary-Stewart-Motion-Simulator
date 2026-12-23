r"""The built plugin_cobra27.dll against a synthetic Cobra page (a TEST name, never the game's), through its exports as the app
calls them: process() at 60 Hz on one thread, stream_read every 1 ms on another. The page is written in bursts, the way a
game does it: 16 or 17 physics steps at once per picture.

Checks: exactly one sample per 10 ms of car time, no gap and no repeat; with raw_emit every step; the time stamp is the car's
clock; each axis carries the right value with the right sign; a pause fades to zero and comes back as a RESYNC; a reset drive and
a new session are followed; the writer gone (process ended) is noticed.
  python test_cobra_plugin.py --dll ...\plugin-dlls\plugin_cobra27.dll"""
import argparse,ctypes as C,math,os,struct,threading,time
class Ctx(C.Structure):_fields_=[('timestamp',C.c_double),('dt',C.c_double),('frame_number',C.c_int),('sample_rate',C.c_float),('output',C.c_float*6),('raw_input',C.c_float*6)]
class Smp(C.Structure):_fields_=[('struct_size',C.c_uint32),('flags',C.c_uint32),('seq',C.c_uint64),('t_arrival_s',C.c_double),('t_src_us',C.c_uint64),('output',C.c_float*6),('raw_input',C.c_float*6)]
class Inf(C.Structure):_fields_=[('struct_size',C.c_uint32),('reserved',C.c_uint32),('t_now_s',C.c_double),('overruns',C.c_uint64),('pending',C.c_uint64),('last_seq',C.c_uint64)]
class Stat(C.Structure):_fields_=[('name',C.c_char_p),('value',C.c_double),('text',C.c_char_p)]
K=C.WinDLL('kernel32',use_last_error=True)
K.CreateFileMappingA.restype=C.c_void_p;K.CreateFileMappingA.argtypes=[C.c_void_p,C.c_void_p,C.c_uint32,C.c_uint32,C.c_uint32,C.c_char_p]
K.MapViewOfFile.restype=C.c_void_p;K.MapViewOfFile.argtypes=[C.c_void_p,C.c_uint32,C.c_uint32,C.c_uint32,C.c_size_t]
K.CreateEventA.restype=C.c_void_p;K.CreateEventA.argtypes=[C.c_void_p,C.c_int,C.c_int,C.c_char_p];K.SetEvent.argtypes=[C.c_void_p]
def qpc():
    v=C.c_uint64();K.QueryPerformanceCounter(C.byref(v));return v.value
def qpf():
    v=C.c_uint64();K.QueryPerformanceFrequency(C.byref(v));return v.value
SIZE=64+4096*424
class Page:
    def __init__(s,name):
        s.h=K.CreateFileMappingA(C.c_void_p(-1),None,4,0,SIZE,name.encode());assert s.h;s.p=K.MapViewOfFile(s.h,2,0,0,SIZE);assert s.p;s.n=0;s.session()
    def u64(s,i,v):C.c_uint64.from_address(s.p+8*i).value=v
    def session(s):
        s.u64(0,0);s.epoch=qpc();s.n=0;s.event=K.CreateEventA(None,0,0,b'Local\\CobraReady162_%d_1'%s.epoch)
        for i,v in((4,0),(1,s.epoch),(2,1000),(3,1),(5,qpf()),(6,0),(7,os.getpid())):s.u64(i,v)
        s.u64(0,15001)
    def write(s,ticks,truth):
        for t in ticks:
            s.n+=1;d=[0.]*51;d[0]=float(t);d[20:29]=truth(t);at=s.p+64+((s.n-1)%4096)*424
            C.c_uint64.from_address(at).value=0;C.memmove(at+8,struct.pack('<Q51d',qpc(),*d),416);C.c_uint64.from_address(at).value=s.n
        s.u64(4,s.n);K.SetEvent(s.event)
def truth(t):
    w=2*math.pi*t/1000
    return [9.80665*.5*math.sin(w*.7),9.80665*.8*math.sin(w*.5+1),9.80665*.3*math.sin(w*2),.10*math.sin(w*.3),.05*math.sin(w*.4+.5),3.,0.,0.,.6*math.sin(w*.6)]
def expect(t):
    # surge, sway, heave in g; roll, pitch in rad; yaw rate the other way round: the Cobra's + is a right turn
    d=truth(t);v=[d[0]/9.80665,d[1]/9.80665,d[2]/9.80665,d[3],d[4],-d[8]];lo=(1.5,1.5,1,.5,.5,1.5);hi=(1.,1.5,1,.5,.5,1.5)
    return [100*max(-1,min(1,x/(h if x>=0 else l))) for x,l,h in zip(v,lo,hi)]
def main():
    a=argparse.ArgumentParser();a.add_argument('--dll',required=True);a=a.parse_args()
    name='Local\\CobraTest27_%d'%os.getpid();os.environ['STEWART_COBRA_PAGE']=name;C.cdll.msvcrt._putenv(('STEWART_COBRA_PAGE='+name).encode())
    page=Page(name);d=C.CDLL(a.dll)
    d.stewart_plugin_init.argtypes=[C.c_float];d.stewart_plugin_process.argtypes=[C.POINTER(Ctx)];d.stewart_plugin_set_param.argtypes=[C.c_char_p,C.c_float]
    d.stewart_plugin_stream_read.argtypes=[C.c_void_p,C.c_int,C.c_int,C.POINTER(Inf),C.c_int]
    def stats():
        q=(Stat*64)();n=d.stewart_plugin_get_stats(q,64,C.sizeof(Stat));return {q[i].name.decode():(q[i].text.decode() if q[i].text else q[i].value) for i in range(n)}
    got=[];stop=False
    def reader():
        b=(Smp*256)();f=Inf()
        while not stop:
            for i in range(d.stewart_plugin_stream_read(b,256,80,C.byref(f),40)):got.append((b[i].seq,b[i].flags,b[i].t_src_us,tuple(b[i].output)))
            time.sleep(.001)
    def drive(first,seconds,pump=True):
        t=first;t0=time.perf_counter();k=0
        while t<first+seconds*1000:
            k+=1;end=min(first+int(seconds*1000),first+int(k*1000/60));page.write(range(t,end),truth);t=end
            c=Ctx();d.stewart_plugin_process(C.byref(c));time.sleep(max(0,t0+k/60-time.perf_counter()))
        time.sleep(.03);d.stewart_plugin_process(C.byref(c));return t,list(c.output)
    def check(ok,what):
        print(('ok    ' if ok else 'FAIL  ')+what,flush=True);bad.append(what) if not ok else None
    bad=[];assert d.stewart_plugin_init(100.)==0;th=threading.Thread(target=reader,daemon=True);th.start();time.sleep(.3)
    t,out=drive(1,4)
    q=got[:];ticks=[x[2]//1000 for x in q]
    check(len(q)>=395 and all(b-a==10 for a,b in zip(ticks,ticks[1:])),f'one sample per 10 ms of car time, none lost ({len(q)} in 4 s)')
    check(all(b[0]-a[0]==1 for a,b in zip(q,q[1:])),'sequence rises by one');check(bool(q[0][1]&4) and not any(x[1]&4 for x in q[1:]),'only the first is a new start')
    check(max(abs(x-y) for s in q for x,y in zip(s[3],expect(s[2]//1000)))<.01,'every axis has the right value and sign')
    check(max(abs(x-y) for x,y in zip(out,expect(t-1)))<3,'the live preview follows')
    for _ in range(60):c=Ctx();d.stewart_plugin_process(C.byref(c));time.sleep(1/60)
    check(max(map(abs,c.output))==0 and stats()['state']=='STALLED','a pause fades to zero')
    n=len(got);t,_=drive(t,1);check(len(got)-n>=98 and bool(got[n][1]&4),'driving again starts as a new run')
    n=len(got);t,_=drive(1,1);check(len(got)-n>=98 and bool(got[n][1]&4) and got[n][2]<=20000,'a reset drive is followed')
    d.stewart_plugin_set_param(b'raw_emit',1.);n=len(got);t,_=drive(t,2);z=[x[2]//1000 for x in got[n:]]
    check(len(z)>=1990 and all(b-a==1 for a,b in zip(z,z[1:])),f'every sample on request ({len(z)} in 2 s)')
    page.session();n=len(got);t,_=drive(1,1);check(len(got)-n>=980 and bool(got[n][1]&4),'a new session is followed')
    s=stats();print({k:s[k] for k in('rx_total','missed','bad_value','sessions','restarts','delay_mean_ms','delay_max_ms','event_wakes','stream_overruns')})
    check(s['missed']==0 and s['bad_value']==0 and s['stream_overruns']==0,'nothing missed');check(s['event_wakes']>100,'woken by the game, not by polling')
    page.u64(7,4);page.u64(7,0x7ffffff0);time.sleep(1.3);d.stewart_plugin_process(C.byref(c));check(stats()['state']=='NO_GAME','the game gone is noticed')
    stop=True;th.join();d.stewart_plugin_shutdown();print('COBRA27 PLUGIN','PASS' if not bad else 'FAIL '+str(bad));return bool(bad)
if __name__=='__main__':raise SystemExit(main())
