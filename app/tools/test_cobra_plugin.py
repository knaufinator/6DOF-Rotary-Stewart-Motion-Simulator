"""Exercise the actual Windows DLL in isolation. Never run a motion controller."""
import ctypes as c
import mmap,sys,socket,struct,time
from pathlib import Path

class Context(c.Structure):
    _fields_=[('timestamp',c.c_double),('dt',c.c_double),('frame',c.c_int),('rate',c.c_float),
              ('output',c.c_float*6),('raw',c.c_float*6)]

def qpc():
    value=c.c_longlong()
    assert c.windll.kernel32.QueryPerformanceCounter(c.byref(value))
    return value.value

def verify(path):
    k=c.windll.kernel32
    k.OpenFileMappingW.restype=c.c_void_p
    name=r'Local\CobraPhysics150'
    if k.OpenFileMappingW(4,False,name):raise RuntimeError('Close the game and receiver before testing the standalone DLL')
    lib=c.CDLL(str(path.resolve()))
    lib.stewart_plugin_info.restype=c.POINTER(c.c_uint32)
    assert lib.stewart_plugin_info().contents.value==1
    freq=c.c_longlong()
    assert k.QueryPerformanceFrequency(c.byref(freq))
    with mmap.mmap(-1,64+424*4096,tagname=name) as mem,socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as udp:
        assert lib.stewart_plugin_init(c.c_float(60))==0
        try:
            time.sleep(.07)
            ctx=Context()
            def poll():
                assert lib.stewart_plugin_process(c.byref(ctx))==0
                return list(ctx.output)
            assert poll()==[0]*6
            epoch=qpc()
            for mode in range(2):
                lib.stewart_plugin_set_param(b'transport',c.c_float(mode))
                data=[0.]*51
                data[0]=1
                data[20:23]=[9.80665,-9.80665,0.]
                data[26:29]=[0.,3.141592653589793/4,-3.141592653589793/4]
                row=struct.pack('<2Q51d',1,qpc(),*data)
                if not mode:
                    mem[64:64+424]=row
                    mem[:64]=struct.pack('<8Q',15001,epoch,1000,1,1,freq.value,0,1)
                else:udp.sendto(struct.pack('<3Q',15001,epoch,1000)+row,('127.0.0.1',47727))
                time.sleep(.035)
                assert poll()==[50.,-50.,0.,0.,25.,-25.],poll()
                time.sleep(.11)
                assert poll()==[0]*6
                print('PASS',('memory','UDP')[mode],'signed axes and stale zero')
        finally:
            lib.stewart_plugin_shutdown()
if __name__=='__main__':verify(Path(sys.argv[1]))
