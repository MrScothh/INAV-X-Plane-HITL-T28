"""Windows process priority: the simulator, the SITL and this tool at High, so the frames between the simulator and
INAV do not wait behind the rest of the PC (X-Plane at normal priority left gaps of seconds on a busy PC)."""
import ctypes
import os
import re
import subprocess

HIGH = 0x80                         # HIGH_PRIORITY_CLASS


def _kernel32():
    from ctypes import wintypes as w
    k = ctypes.WinDLL("kernel32")
    for fn, res, args in ((k.OpenProcess, w.HANDLE, [w.DWORD, w.BOOL, w.DWORD]),
                          (k.GetPriorityClass, w.DWORD, [w.HANDLE]),
                          (k.SetPriorityClass, w.BOOL, [w.HANDLE, w.DWORD]),
                          (k.CloseHandle, w.BOOL, [w.HANDLE])):
        fn.restype, fn.argtypes = res, args
    return k


def set_priority(pid, cls=HIGH):
    """The process at this priority class; returns the class it had, or None where it could not be changed."""
    if os.name != "nt" or not pid:
        return None
    k = _kernel32()
    h = k.OpenProcess(0x0200 | 0x1000, False, pid)      # PROCESS_SET_INFORMATION | PROCESS_QUERY_LIMITED_INFORMATION
    if not h:
        return None
    try:
        old = k.GetPriorityClass(h)
        return old if old and k.SetPriorityClass(h, cls) else None
    finally:
        k.CloseHandle(h)


def pids_of(image):
    """The PIDs of the running processes of this image name (e.g. X-Plane.exe)."""
    if os.name != "nt":
        return []
    out = subprocess.run(["tasklist", "/FI", "IMAGENAME eq %s" % image, "/FO", "CSV", "/NH"], capture_output=True,
                         text=True).stdout
    return [int(m) for m in re.findall(r'"%s","(\d+)"' % re.escape(image), out)]


def raise_all(pids, log, what):
    """pids at High; returns {pid: class before} to put back."""
    before = {}
    for pid in pids:
        old = set_priority(pid)
        if old is not None:
            before[pid] = old
    if before:
        log("%s at high priority" % what)
    return before


def restore(before):
    for pid, cls in before.items():
        set_priority(pid, cls)
