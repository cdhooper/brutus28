"""Operations behind galctl and the galre MCP server.

galre is a long-running batch tool that drives a Brutus-28 over one serial
port.  A run is started with nohup on the board's host and left to write its
result to disk; these helpers start, inspect and stop such runs over ssh, so
the host stays a plain ssh target with no extra software on it.

A run named NAME keeps four files under the runs directory:
  NAME/            the galre output directory (-o): capture.jsonl, report.txt,
                   and NAME.pld / NAME.jed once it reverses
  NAME.log         galre's stdout and stderr
  NAME.status      "start HH:MM:SS" then "exit CODE HH:MM:SS" (or "stopped")
  NAME.pid         the galre process id, for stop (removed when it exits)

Configuration (environment, with defaults for the eebugs Brutus-28 on asgard):
  GALRE_SSH    ssh destination and options, e.g. "asgard" or
               "-J my.scsi.me asgard"            (default: "asgard")
  GALRE_SRC    galtools directory on the host
  GALRE_RUNS   runs directory on the host
  GALRE_PORT   the Brutus-28 serial device on the host
  GALRE_PY     python on the host                (default: "python3")
"""
import os
import re
import shlex
import subprocess
import tempfile
import time

DEVICES = ("GAL16V8", "GAL20V8", "GAL22V10")
SOCKETS = ("dip20", "dip24", "plcc20", "plcc28")
_NAME_RE = re.compile(r"\A[A-Za-z0-9][A-Za-z0-9_.-]{0,63}\Z")


def _cfg():
    return {
        "ssh": os.environ.get("GALRE_SSH", "asgard"),
        "src": os.environ.get(
            "GALRE_SRC", "/home/stepan/tmp/galre-reglatch/src-bf4/galtools"),
        "runs": os.environ.get("GALRE_RUNS", "/home/stepan/tmp/galre-reglatch/runs"),
        "port": os.environ.get(
            "GALRE_PORT",
            "/dev/serial/by-id/usb-eebugs_Brutus28_9d70511N1G6224C-if00"),
        "py": os.environ.get("GALRE_PY", "python3"),
    }


def _ssh_base(cfg):
    # keepalives so a jump host does not drop an idle control connection
    return ["ssh", "-o", "ServerAliveInterval=20", "-o", "ServerAliveCountMax=6",
            "-o", "BatchMode=yes"] + shlex.split(cfg["ssh"])


def _sh(cfg, script, timeout=60, input_bytes=None):
    """Run a /bin/sh script on the host, return (rc, stdout, stderr)."""
    cmd = _ssh_base(cfg) + ["sh", "-s"]
    p = subprocess.run(cmd, input=(input_bytes if input_bytes is not None
                                   else script.encode()),
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                       timeout=timeout)
    return p.returncode, p.stdout.decode(errors="replace"), p.stderr.decode(errors="replace")


def _check_name(name):
    if not _NAME_RE.match(name or ""):
        raise ValueError("run name must be 1-64 chars of [A-Za-z0-9_.-] "
                         "and not start with . or -")


class GalreError(RuntimeError):
    pass


# -- read-only --------------------------------------------------------------

def list_runs(cfg=None):
    """Every run under the runs directory, newest first, with its state."""
    cfg = cfg or _cfg()
    R = shlex.quote(cfg["runs"])
    script = f"""
cd {R} 2>/dev/null || exit 0
for s in *.status; do
  [ -e "$s" ] || continue
  n=${{s%.status}}
  pid=$(cat "$n.pid" 2>/dev/null)
  alive=0
  [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null && alive=1
  st=$(tr '\\n' '~' < "$s")
  cap=$(stat -c %s "$n/capture.jsonl" 2>/dev/null || echo 0)
  printf '%s\\t%s\\t%s\\t%s\\n' "$n" "$alive" "$cap" "$st"
done
"""
    rc, out, err = _sh(cfg, script, timeout=40)
    if rc != 0 and not out:
        raise GalreError(err.strip() or "could not list runs")
    runs = []
    for line in out.splitlines():
        parts = line.split("\t", 3)
        if len(parts) != 4:
            continue
        name, alive, cap, st = parts
        st = st.replace("~", " ").strip()
        running = alive == "1" and "exit " not in st and "stopped" not in st
        runs.append({"name": name, "running": running,
                     "capture_bytes": int(cap or 0), "status": st})
    runs.sort(key=lambda r: (not r["running"], r["name"]))
    return runs


def status(name, log_lines=14, cfg=None):
    """Live state of one run: running/done/failed, elapsed, capture growth,
    and the tail of the log."""
    cfg = cfg or _cfg()
    _check_name(name)
    R = cfg["runs"]
    q = shlex.quote
    script = f"""
cd {q(R)} 2>/dev/null || {{ echo "NORUNS"; exit 0; }}
N={q(name)}
printf 'STATUS\\t%s\\n' "$(tr '\\n' '~' < "$N.status" 2>/dev/null)"
PID=$(cat "$N.pid" 2>/dev/null); printf 'PID\\t%s\\n' "$PID"
if [ -n "$PID" ] && kill -0 "$PID" 2>/dev/null; then printf 'ALIVE\\t1\\n'; else printf 'ALIVE\\t0\\n'; fi
printf 'LOGSIZE\\t%s\\n' "$(stat -c %s "$N.log" 2>/dev/null || echo 0)"
printf 'CAPSIZE\\t%s\\n' "$(stat -c %s "$N/capture.jsonl" 2>/dev/null || echo 0)"
printf 'CAPMTIME\\t%s\\n' "$(stat -c %Y "$N/capture.jsonl" 2>/dev/null || echo 0)"
printf 'NOW\\t%s\\n' "$(date +%s)"
printf 'HAVEPLD\\t%s\\n' "$([ -f "$N/$N.pld" ] && echo 1 || echo 0)"
echo '---LOGTAIL---'
tail -n {int(log_lines)} "$N.log" 2>/dev/null
"""
    rc, out, err = _sh(cfg, script, timeout=40)
    if "NORUNS" in out and "---LOGTAIL---" not in out:
        raise GalreError("runs directory not found on the host")
    head, _, tail = out.partition("\n---LOGTAIL---\n")
    fields = {}
    for line in head.splitlines():
        k, _, v = line.partition("\t")
        fields[k] = v
    st = fields.get("STATUS", "").replace("~", " ").strip()
    alive = fields.get("ALIVE") == "1"
    exited = "exit " in st
    stopped = "stopped" in st
    exit_code = None
    m = re.search(r"exit (\d+)", st)
    if m:
        exit_code = int(m.group(1))
    if not st and not tail.strip():
        raise GalreError(f"no run named {name!r} on the host")
    state = ("running" if (alive and not exited and not stopped)
             else "stopped" if stopped
             else "done" if exit_code == 0
             else "failed" if exited else "unknown")
    now = int(fields.get("NOW") or 0)
    capmtime = int(fields.get("CAPMTIME") or 0)
    return {
        "name": name,
        "state": state,
        "exit_code": exit_code,
        "status_line": st,
        "pid": fields.get("PID") or None,
        "capture_bytes": int(fields.get("CAPSIZE") or 0),
        "capture_idle_s": (now - capmtime) if (now and capmtime) else None,
        "have_pld": fields.get("HAVEPLD") == "1",
        "log_tail": tail.rstrip("\n"),
    }


def tail(name, lines=40, cfg=None):
    cfg = cfg or _cfg()
    _check_name(name)
    q = shlex.quote
    script = f'tail -n {int(lines)} {q(cfg["runs"])}/{q(name)}.log 2>/dev/null'
    _, out, _ = _sh(cfg, script, timeout=40)
    return out.rstrip("\n")


def result(name, cfg=None):
    """The recovered .pld (and the report's final lines) for a finished run."""
    cfg = cfg or _cfg()
    _check_name(name)
    q = shlex.quote
    R, N = q(cfg["runs"]), q(name)
    script = f"""
echo '---PLD---'; cat {R}/{N}/{N}.pld 2>/dev/null
echo '---REPORT_TAIL---'; tail -n 6 {R}/{N}/report.txt 2>/dev/null
echo '---JED---'; [ -f {R}/{N}/{N}.jed ] && echo present || echo missing
"""
    _, out, _ = _sh(cfg, script, timeout=40)
    pld = _between(out, "---PLD---", "---REPORT_TAIL---")
    rep = _between(out, "---REPORT_TAIL---", "---JED---")
    jed = _between(out, "---JED---", None).strip()
    if not pld.strip():
        raise GalreError(f"no .pld for {name!r} yet (run not finished, or it "
                         "stopped with no equations)")
    return {"name": name, "pld": pld.strip(), "report_tail": rep.strip(),
            "jed_present": jed == "present"}


def _between(text, a, b):
    i = text.find(a)
    if i < 0:
        return ""
    i += len(a)
    j = text.find(b, i) if b else len(text)
    return text[i:j if j >= 0 else len(text)]


# -- control ----------------------------------------------------------------

def _port_busy(cfg):
    """True if something already holds the serial port (a run in progress)."""
    q = shlex.quote
    rc, out, _ = _sh(cfg, f'fuser {q(cfg["port"])} 2>/dev/null && echo BUSY || echo FREE',
                     timeout=30)
    return "BUSY" in out


def run(name, device, socket, fix=None, extra=None, cfg=None, allow_busy=False):
    """Start a galre board run under nohup; return {name, pid}.

    Refuses if the board is busy or a run of that name already exists, so a
    live capture is never clobbered.  device/socket are validated; fix is the
    --fix string (e.g. "6-9=0,13=1"); extra is a list of additional args.
    """
    cfg = cfg or _cfg()
    _check_name(name)
    if device not in DEVICES:
        raise ValueError(f"device must be one of {DEVICES}")
    if socket not in SOCKETS:
        raise ValueError(f"socket must be one of {SOCKETS}")
    extra = list(extra or [])
    for a in extra:
        if not re.fullmatch(r"[A-Za-z0-9=,._/-]+", a or ""):
            raise ValueError(f"refusing odd extra arg {a!r}")
    if fix and not re.fullmatch(r"[0-9=,-]+", fix):
        raise ValueError("fix must look like 6-9=0,13=1")

    R, q = cfg["runs"], shlex.quote
    rc, out, _ = _sh(cfg, f'[ -e {q(R)}/{q(name)} ] || [ -e {q(R)}/{q(name)}.status ] '
                          f'&& echo EXISTS || echo OK', timeout=30)
    if "EXISTS" in out:
        raise GalreError(f"a run named {name!r} already exists; pick another name")
    if not allow_busy and _port_busy(cfg):
        raise GalreError("the Brutus-28 serial port is busy — another run is "
                         "in progress. Stop it first, or pass allow_busy.")

    argv = [cfg["py"], "-u", f"{cfg['src']}/galre.py", "board",
            "-d", device, "-s", socket, "-p", cfg["port"], "-t", name,
            "-o", f"{R}/{name}"]
    if fix:
        argv += ["--fix", fix]
    argv += extra
    cmdline = " ".join(shlex.quote(a) for a in argv)
    # the wrapper records galre's own pid (the port holder) for a clean stop
    wrapper = (
        "#!/bin/sh\n"
        f'echo "start $(date +%T)" > {shlex.quote(R)}/{shlex.quote(name)}.status\n'
        f'{cmdline} > {shlex.quote(R)}/{shlex.quote(name)}.log 2>&1 &\n'
        f'echo $! > {shlex.quote(R)}/{shlex.quote(name)}.pid\n'
        "wait $!\n"
        f'echo "exit $? $(date +%T)" >> {shlex.quote(R)}/{shlex.quote(name)}.status\n'
        f'rm -f {shlex.quote(R)}/{shlex.quote(name)}.pid\n'
    )
    with tempfile.NamedTemporaryFile("w", suffix=".sh", delete=False) as tf:
        tf.write(wrapper)
        local = tf.name
    try:
        dest = f'{R}/run_{name}.sh'
        scp = (["scp", "-o", "BatchMode=yes"]
               + _scp_opts(cfg) + [local, _scp_target(cfg, dest)])
        p = subprocess.run(scp, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=60)
        if p.returncode != 0:
            raise GalreError("scp of the run wrapper failed: "
                             + p.stderr.decode(errors="replace").strip())
        launch = (f'chmod +x {q(dest)}; cd {q(R)} && nohup {q(dest)} >/dev/null 2>&1 & '
                  f'for i in 1 2 3 4 5 6 7 8 9 10; do '
                  f'[ -f {q(R)}/{q(name)}.pid ] && break; sleep 0.3; done; '
                  f'cat {q(R)}/{q(name)}.pid 2>/dev/null')
        rc, out, err = _sh(cfg, launch, timeout=40)
        pid = out.strip().splitlines()[-1].strip() if out.strip() else ""
        if not pid.isdigit():
            raise GalreError("launched, but no pid appeared — check status")
        return {"name": name, "pid": pid, "device": device, "socket": socket,
                "fix": fix, "extra": extra}
    finally:
        os.unlink(local)


def _scp_opts(cfg):
    # translate GALRE_SSH ("-J host2 host") into scp's equivalent, minus the host
    toks = shlex.split(cfg["ssh"])
    opts = []
    i = 0
    while i < len(toks) - 1:  # everything but the trailing host
        opts.append(toks[i])
        i += 1
    return opts


def _scp_target(cfg, remotepath):
    host = shlex.split(cfg["ssh"])[-1]
    return f"{host}:{remotepath}"


def stop(name, cfg=None):
    """Stop a running galre: kill its process, then send 0x03 on the serial
    port so the firmware aborts and powers the PLD off, and mark the status."""
    cfg = cfg or _cfg()
    _check_name(name)
    R, PORT, q = cfg["runs"], cfg["port"], shlex.quote
    script = f"""
N={q(name)}
PID=$(cat {q(R)}/$N.pid 2>/dev/null)
if [ -n "$PID" ] && kill -0 "$PID" 2>/dev/null; then
  kill "$PID" 2>/dev/null
  for i in 1 2 3 4 5; do kill -0 "$PID" 2>/dev/null || break; sleep 0.4; done
  kill -0 "$PID" 2>/dev/null && kill -9 "$PID" 2>/dev/null
  KILLED=1
else
  KILLED=0
fi
# abort the firmware and power the PLD off
printf '\\003' > {q(PORT)} 2>/dev/null && ABORT=1 || ABORT=0
echo "stopped $(date +%T)" >> {q(R)}/$N.status
rm -f {q(R)}/$N.pid
echo "KILLED=$KILLED ABORT=$ABORT PID=$PID"
"""
    rc, out, err = _sh(cfg, script, timeout=40)
    line = out.strip().splitlines()[-1] if out.strip() else ""
    killed = "KILLED=1" in line
    return {"name": name, "stopped": killed, "detail": line,
            "note": ("killed galre and sent 0x03 to power the PLD off" if killed
                     else "no live process found; sent 0x03 and marked stopped")}
