"""INAV's SITL started and stopped by the bridge: its own TCP ports and eeprom, no --sim (the bridge feeds it over
MSP_SIMULATOR, as a flight controller in HITL).

On Windows the SITL can also run as the Linux build inside WSL (--sitl-wsl): the Windows build's main loop is held to
Windows' 15.6 ms timer (64 Hz), the Linux one runs at INAV's rate. It is reached on the WSL address, since forwarding
of localhost from Windows to WSL is not always on."""
import os
import re
import socket
import subprocess
import sys
import time


def to_wsl_path(path, distro=None):
    """D:/a/b or D:\\a\\b as WSL sees it: its own wslpath when a distribution is given (drives need not be under
    /mnt), else /mnt/d/a/b."""
    path = os.path.abspath(path).replace("\\", "/")
    if distro:
        r = subprocess.run(["wsl.exe", "-d", distro, "--exec", "wslpath", "-a", path], capture_output=True, text=True,
                           timeout=30)
        if r.returncode == 0 and r.stdout.strip():
            return r.stdout.strip()
    m = re.match(r"([A-Za-z]):/(.*)", path)
    return "/mnt/%s/%s" % (m.group(1).lower(), m.group(2)) if m else path


class Sitl:
    def __init__(self, exe, workdir, port=5760, log=print, wsl=None):
        self.exe = os.path.abspath(exe)
        self.workdir = os.path.abspath(workdir)
        self.port = port
        self.log = log
        self.wsl = wsl
        eeprom = os.path.join(self.workdir, "eeprom.bin")
        self.eeprom = to_wsl_path(eeprom, wsl) if wsl else eeprom.replace("\\", "/")
        self.host = "127.0.0.1"
        self.hosts = ["127.0.0.1"]
        self.proc = None
        self.out = None

    @property
    def target(self):
        return "%s:%d" % (self.host, self.port)

    def _wsl(self, *args):
        return subprocess.run(["wsl.exe", "-d", self.wsl, "--exec"] + list(args), capture_output=True, text=True,
                              timeout=30)

    def start(self, wait_s=20.0):
        if not os.path.isfile(self.exe):
            sys.exit("no SITL at %s" % self.exe)
        os.makedirs(self.workdir, exist_ok=True)
        # INAV 8's SITL has no --tcpbaseport and stops at it; 5760 is the default of every version
        args = ["--path=" + self.eeprom] + ([] if self.port == 5760 else ["--tcpbaseport=%d" % self.port])
        if self.wsl:
            r = self._wsl("hostname", "-I")
            if r.returncode != 0 or not r.stdout.split():
                sys.exit("WSL distribution %s does not answer: wsl.exe -l -v lists them" % self.wsl)
            # localhost forwarding may be off, and the distribution may have other addresses (docker): the SITL's is
            # the one it answers on
            self.hosts = ["127.0.0.1"] + r.stdout.split()
            cmd = ["wsl.exe", "-d", self.wsl, "--cd", to_wsl_path(self.workdir, self.wsl), "--exec",
                   to_wsl_path(self.exe, self.wsl)] + args
        else:
            cmd = [self.exe] + args
        left = self.pids()
        if left:
            # a run stopped hard leaves its SITL: same folder, same eeprom, so it is ours to stop
            self.log("a SITL left by an earlier run in %s: stopping it (PID %s)" % (self.workdir, ", ".join(map(str, left))))
            self._kill(left)
            time.sleep(1.0)
        if self._port_open():
            sys.exit("TCP port %d is taken on %s: another SITL running? pick another with --sitl-port"
                     % (self.port, self.host))
        self.out = open(os.path.join(self.workdir, "sitl.log"), "ab")
        flags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0
        self.proc = subprocess.Popen(cmd, cwd=self.workdir, stdout=self.out, stderr=subprocess.STDOUT,
                                     creationflags=flags)
        self.wait_ready(wait_s)
        self.log("SITL %s%s on %s, eeprom %s" % (os.path.basename(self.exe), " in WSL %s" % self.wsl if self.wsl else "",
                                                 self.target, self.eeprom))

    def _port_open(self):
        for host in [self.host] + [h for h in self.hosts if h != self.host]:
            try:
                socket.create_connection((host, self.port), timeout=0.3).close()
                self.host = host
                return True
            except OSError:
                pass
        return False

    def wait_ready(self, wait_s=20.0):
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            if self._port_open():
                time.sleep(0.5)
                return
            if self.proc and self.proc.poll() is not None and not self.pids():
                break
            time.sleep(0.2)
        hint = " (INAV 8's SITL takes no other port than 5760)" if self.port != 5760 else ""
        sys.exit("the SITL did not open TCP port %d%s (see %s)" % (self.port, hint, os.path.join(self.workdir, "sitl.log")))

    def restarted(self, wait_s=20.0):
        """After a save the SITL restarts itself: wait for its port to close and open again."""
        end = time.monotonic() + 5.0
        while time.monotonic() < end and self._port_open():
            time.sleep(0.1)
        self.wait_ready(wait_s)

    def pids(self):
        """Every process of this SITL, its restarts included: the ones started with our eeprom path."""
        key = "--path=" + self.eeprom
        if self.wsl:
            r = self._wsl("pgrep", "-f", "--", key)
            return [int(p) for p in r.stdout.split() if p.isdigit()]
        pids = []
        if os.name == "nt":
            # the Windows (Cygwin) build restarts itself after a save as a new process whose command line Windows
            # shows without arguments: find it by the TCP port it listens on as well
            ps = ("$a = Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*%s*' -and "
                  "$_.ProcessId -ne $PID -and $_.Name -notmatch '^(powershell|python|pwsh)' } | "
                  "ForEach-Object { $_.ProcessId }; "
                  "$b = Get-NetTCPConnection -State Listen -LocalPort %d -ErrorAction SilentlyContinue | "
                  "ForEach-Object { $_.OwningProcess } | Where-Object { "
                  "(Get-CimInstance Win32_Process -Filter \"ProcessId=$_\").ExecutablePath -eq '%s' }; "
                  "@($a) + @($b) | Sort-Object -Unique"
                  % (key.replace("'", "''"), self.port, self.exe.replace("'", "''")))
            r = subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True, text=True)
            pids = [int(p) for p in r.stdout.split() if p.isdigit() and int(p) > 4]
        else:
            for p in os.listdir("/proc"):
                if p.isdigit():
                    try:
                        with open("/proc/%s/cmdline" % p, "rb") as f:
                            if key.encode() in f.read():
                                pids.append(int(p))
                    except OSError:
                        pass
        return [p for p in pids if p != os.getpid()]

    def stop(self):
        self._kill(self.pids())
        if self.proc:
            try:
                self.proc.kill()
            except OSError:
                pass
        if self.out:
            self.out.close()
        self.log("SITL stopped")

    def _kill(self, pids):
        for pid in pids:
            try:
                if self.wsl:
                    self._wsl("kill", str(pid))
                elif os.name == "nt":
                    subprocess.run(["taskkill", "/F", "/PID", str(pid)], capture_output=True)
                else:
                    os.kill(pid, 9)
            except (OSError, subprocess.SubprocessError):
                pass
