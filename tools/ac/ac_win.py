r"""ac_win.py: the few Win32 calls the AC tools need (named file mappings, priority, power-throttling opt-out). ctypes only."""
import ctypes, ctypes.wintypes as W

k32 = ctypes.WinDLL("kernel32", use_last_error=True)
k32.CreateFileMappingW.restype = W.HANDLE
k32.CreateFileMappingW.argtypes = [W.HANDLE, ctypes.c_void_p, W.DWORD, W.DWORD, W.DWORD, W.LPCWSTR]
k32.OpenFileMappingW.restype = W.HANDLE
k32.OpenFileMappingW.argtypes = [W.DWORD, W.BOOL, W.LPCWSTR]
k32.MapViewOfFile.restype = ctypes.c_void_p
k32.MapViewOfFile.argtypes = [W.HANDLE, W.DWORD, W.DWORD, W.DWORD, ctypes.c_size_t]
k32.UnmapViewOfFile.argtypes = [ctypes.c_void_p]
k32.CloseHandle.argtypes = [W.HANDLE]
k32.GetCurrentProcess.restype = W.HANDLE
k32.SetPriorityClass.argtypes = [W.HANDLE, W.DWORD]
FILE_MAP_READ, FILE_MAP_WRITE, PAGE_READWRITE = 0x4, 0x2, 0x4
INVALID_HANDLE_VALUE = W.HANDLE(-1).value
HIGH, ABOVE_NORMAL, BELOW_NORMAL, IDLE = 0x80, 0x8000, 0x4000, 0x40
ERROR_ALREADY_EXISTS = 183


class Mapping:
    """A named page: create=True makes it (writer; refuses one that already exists), else opens it read-only (None if absent)."""
    def __init__(self, name, size, create=False):
        self.name, self.size = name, size
        if create:
            self.h = k32.CreateFileMappingW(INVALID_HANDLE_VALUE, None, PAGE_READWRITE, 0, size, name)
            if not self.h: raise OSError("CreateFileMapping %s: %d" % (name, ctypes.get_last_error()))
            if ctypes.get_last_error() == ERROR_ALREADY_EXISTS:
                k32.CloseHandle(self.h); raise OSError("%s already exists: another writer (AC?) owns it" % name)
            self.p = k32.MapViewOfFile(self.h, FILE_MAP_WRITE | FILE_MAP_READ, 0, 0, size)
        else:
            self.h = k32.OpenFileMappingW(FILE_MAP_READ, False, name)
            if not self.h: raise FileNotFoundError(name)
            self.p = k32.MapViewOfFile(self.h, FILE_MAP_READ, 0, 0, size)
        if not self.p: k32.CloseHandle(self.h); raise OSError("MapViewOfFile %s: %d" % (name, ctypes.get_last_error()))

    def read(self, off=0, n=None):
        return ctypes.string_at(self.p + off, self.size - off if n is None else n)

    def write(self, off, b):
        b = bytes(b); ctypes.memmove(self.p + off, b, len(b))

    def i32(self, off):
        return ctypes.c_int32.from_address(self.p + off).value

    def close(self):
        if self.p: k32.UnmapViewOfFile(self.p); self.p = None
        if self.h: k32.CloseHandle(self.h); self.h = None


def exists(name):
    h = k32.OpenFileMappingW(FILE_MAP_READ, False, name)
    if h: k32.CloseHandle(h); return True
    return False


def set_priority(cls):
    return bool(k32.SetPriorityClass(k32.GetCurrentProcess(), cls))


def no_power_throttling():
    """SetProcessInformation(ProcessPowerThrottling): execution speed + timer resolution not throttled (as replay_proc.py)."""
    class PPTS(ctypes.Structure):
        _fields_ = [("Version", W.ULONG), ("ControlMask", W.ULONG), ("StateMask", W.ULONG)]
    s = PPTS(1, 0x1 | 0x4, 0)
    try: return bool(k32.SetProcessInformation(k32.GetCurrentProcess(), 4, ctypes.byref(s), ctypes.sizeof(s)))
    except Exception: return False  # noqa: BLE001
