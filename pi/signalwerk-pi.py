#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Signalwerk Pi helper (Paket 10b): one RTL-SDR stick on the Raspberry Pi, switched by hand from Signalwerk between
#   adsb – readsb (its own service; Signalwerk reads Beast on port 30005)
#   ism  – rtl_433 (433 / 868 / 315 MHz sensors); its JSON lines go out on port 30433
# Control on port 30100, one line per command:  STATUS  |  MODE adsb  |  MODE ism   ->   "MODE <mode> running" / "MODE <mode> stopped" / "ERR ..."
# Only the standard library. Runs as root (systemd), because it starts and stops the readsb service.
import os, shlex, socket, subprocess, threading, time

CONTROL_PORT = int(os.environ.get("SW_CONTROL_PORT", "30100"))
JSON_PORT = int(os.environ.get("SW_JSON_PORT", "30433"))
ADSB_SERVICE = os.environ.get("SW_ADSB_SERVICE", "readsb")
RTL433 = os.environ.get("SW_RTL433", "rtl_433")
# every band in turn (2 minutes each), the signal level and Unix time in each line
RTL433_ARGS = os.environ.get("SW_RTL433_ARGS", "-f 433.92M -f 868.3M -f 315M -H 120 -M level -M time:unix -F json")
STATE_DIR = "/var/lib/signalwerk-pi"
STATE = os.path.join(STATE_DIR, "mode")

lock = threading.Lock()
mode = "adsb"
proc = None            # rtl_433 while in ism mode
clients = []           # sockets on the JSON port
clients_lock = threading.Lock()


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def systemctl(action):
    subprocess.run(["systemctl", action, ADSB_SERVICE], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def adsb_running():
    r = subprocess.run(["systemctl", "is-active", "--quiet", ADSB_SERVICE], check=False)
    return r.returncode == 0


def broadcast(line):
    with clients_lock:
        dead = []
        for c in clients:
            try:
                c.sendall(line)
            except OSError:
                dead.append(c)
        for c in dead:
            clients.remove(c)
            try:
                c.close()
            except OSError:
                pass


def run_rtl433():
    """Keeps rtl_433 running while the mode is ism; its JSON lines go to every client."""
    global proc
    while True:
        with lock:
            if mode != "ism":
                proc = None
                return
            try:
                proc = subprocess.Popen([RTL433] + shlex.split(RTL433_ARGS), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
            except OSError as e:
                log("rtl_433 startet nicht:", e)
                proc = None
            p = proc
        if p is None:
            time.sleep(5)
            continue
        log("rtl_433 läuft")
        for line in iter(p.stdout.readline, b""):
            if line.startswith(b"{"):
                broadcast(line if line.endswith(b"\n") else line + b"\n")
        p.wait()
        log("rtl_433 beendet")
        time.sleep(3)


def set_mode(m):
    global mode, proc
    with lock:
        if m == mode and (m == "adsb" and adsb_running() or m == "ism" and proc is not None):
            return
        mode = m
        os.makedirs(STATE_DIR, exist_ok=True)
        with open(STATE, "w") as f:
            f.write(m)
        p = proc
    if m == "ism":
        systemctl("stop")
        time.sleep(1.5)            # the stick is free again
        threading.Thread(target=run_rtl433, daemon=True).start()
    else:
        if p is not None:
            p.terminate()
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
        time.sleep(1.5)
        systemctl("start")
    log("Betriebsart", m)


def status():
    with lock:
        m = mode
        running = adsb_running() if m == "adsb" else (proc is not None and proc.poll() is None)
    return "MODE %s %s" % (m, "running" if running else "stopped")


def control_client(c):
    try:
        c.settimeout(10)
        line = c.makefile("r").readline().strip()
        parts = line.split()
        if parts[:1] == ["STATUS"]:
            reply = status()
        elif len(parts) == 2 and parts[0] == "MODE" and parts[1] in ("adsb", "ism"):
            set_mode(parts[1])
            time.sleep(1)
            reply = status()
        else:
            reply = "ERR unbekannter Befehl"
        c.sendall((reply + "\n").encode())
    except OSError:
        pass
    finally:
        c.close()


def serve(port, handler):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", port))
    s.listen(8)
    while True:
        c, _ = s.accept()
        handler(c)


def json_client(c):
    c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    with clients_lock:
        clients.append(c)


def main():
    global mode
    try:
        with open(STATE) as f:
            saved = f.read().strip()
    except OSError:
        saved = "adsb"
    mode = "none"
    set_mode(saved if saved in ("adsb", "ism") else "adsb")
    threading.Thread(target=serve, args=(JSON_PORT, json_client), daemon=True).start()
    log("Steuerung auf Port", CONTROL_PORT, "– Sensoren auf Port", JSON_PORT)
    serve(CONTROL_PORT, lambda c: threading.Thread(target=control_client, args=(c,), daemon=True).start())


if __name__ == "__main__":
    main()
