# SPDX-License-Identifier: GPL-3.0-or-later
"""Signalwerk <-> Funkbude (Paket 10d).

Signalwerk ist für andere Programme ein Funkgerät nach Hamlib "NET rigctl" (Einstellungen -> rigctl-Server, Port 4532).
Dieses Modul gibt der Funkbude zwei Dinge:

  1. SignalwerkLink: fragt jede Sekunde die eingestellte Frequenz und Betriebsart ab und meldet Änderungen
     (on_change(freq_hz, mode)); tune(freq_hz, mode) stellt Signalwerk auf einen Sender.
  2. find_stations(): welche Sender der EiBi-Liste jetzt auf einer Frequenz laufen (Zeit UTC, Wochentage, Frequenz-Toleranz).

Nur die Standardbibliothek. Läuft in einem eigenen Thread; in tkinter die Meldungen mit root.after(0, ...) in den GUI-Thread holen
(attach_tk() macht das).
"""
import csv
import datetime as _dt
import socket
import threading
import time

__all__ = ["SignalwerkLink", "attach_tk", "find_stations", "active_now", "load_eibi"]


class SignalwerkLink:
    """Verbindung zu Signalwerks rigctl-Server; verbindet sich nach Abbrüchen selbst neu."""

    def __init__(self, host="127.0.0.1", port=4532, interval=1.0, on_change=None, on_state=None):
        self.host, self.port, self.interval = host, port, interval
        self.on_change = on_change      # (freq_hz: int, mode: str) bei jeder Änderung
        self.on_state = on_state        # (connected: bool, text: str)
        self.freq_hz = None
        self.mode = None
        self.connected = False
        self._sock = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    # -- Verbindung
    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="signalwerk-link", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        with self._lock:
            self._close()
        if self._thread:
            self._thread.join(timeout=3)

    def _close(self):
        if self._sock:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None

    def _connect(self):
        s = socket.create_connection((self.host, self.port), timeout=3)
        s.settimeout(3)
        self._sock = s
        self._buf = b""

    def _readline(self):
        while b"\n" not in self._buf:
            chunk = self._sock.recv(4096)
            if not chunk:
                raise ConnectionError("Signalwerk hat die Verbindung beendet")
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return line.decode("utf-8", "replace").strip()

    def command(self, cmd, lines=1):
        """Ein rigctl-Befehl; gibt die Antwortzeilen zurück (Ausnahme bei Verbindungsfehler)."""
        with self._lock:
            if self._sock is None:
                self._connect()
            try:
                self._sock.sendall((cmd + "\n").encode())
                return [self._readline() for _ in range(lines)]
            except OSError:
                self._close()
                raise

    def _state(self, ok, text):
        if ok != self.connected:
            self.connected = ok
            if self.on_state:
                self.on_state(ok, text)

    def _run(self):
        while not self._stop.is_set():
            try:
                f = self.command("f")[0]
                m = self.command("m", 2)[0]
                if f.startswith("RPRT"):
                    self._state(True, "Signalwerk: kein Empfänger in der Kette")
                else:
                    self._state(True, "mit Signalwerk verbunden")
                    hz, mode = int(float(f)), m
                    if hz != self.freq_hz or mode != self.mode:
                        self.freq_hz, self.mode = hz, mode
                        if self.on_change:
                            self.on_change(hz, mode)
            except (OSError, ValueError, ConnectionError) as e:
                with self._lock:
                    self._close()
                self._state(False, "Signalwerk nicht erreichbar (%s)" % e)
                self._stop.wait(3)
                continue
            self._stop.wait(self.interval)

    # -- Signalwerk abstimmen
    def tune(self, freq_hz, mode=None):
        """Stellt Signalwerk auf freq_hz (und die Betriebsart: AM, USB, LSB, CW, FM). True bei Erfolg."""
        try:
            ok = self.command("F %d" % int(round(freq_hz)))[0] == "RPRT 0"
            if mode:
                ok = self.command("M %s 0" % mode)[0] == "RPRT 0" and ok
            return ok
        except OSError:
            return False


def attach_tk(root, link, callback, state_callback=None):
    """Meldungen des Links im tkinter-Thread ausführen (root.after); callback(freq_hz, mode)."""
    link.on_change = lambda hz, mode: root.after(0, callback, hz, mode)
    if state_callback:
        link.on_state = lambda ok, text: root.after(0, state_callback, ok, text)
    link.start()
    return link


# ---------------------------------------------------------------- EiBi
_DAYS = {"mo": 1, "tu": 2, "di": 2, "we": 3, "mi": 3, "th": 4, "do": 4, "fr": 5, "sa": 6, "su": 7, "so": 7}


def _days(spec):
    """EiBi-Tage: '' (täglich), 'Mo-Fr', 'Sa/Su', 'Mo,We', '1245' (1 = Montag) -> Menge der Wochentage oder None (unbekannt/unregelmäßig)."""
    s = (spec or "").strip().lower()
    if not s or s in ("daily", "täglich"):
        return set(range(1, 8))
    if s.isdigit():
        return {int(c) for c in s if "1" <= c <= "7"}
    out = set()
    for part in s.replace("/", ",").split(","):
        part = part.strip()
        if "-" in part:
            a, b = part.split("-", 1)
            a, b = _DAYS.get(a[:2]), _DAYS.get(b[:2])
            if not a or not b:
                return None
            d = a
            while True:
                out.add(d)
                if d == b:
                    break
                d = d % 7 + 1
        elif part[:2] in _DAYS:
            out.add(_DAYS[part[:2]])
        else:
            return None
    return out or None


def active_now(time_utc, days="", now=None):
    """Läuft eine Sendung jetzt? time_utc '0600-0800' (auch über Mitternacht, '2400'), days wie in EiBi."""
    now = now or _dt.datetime.now(_dt.timezone.utc)
    t = (time_utc or "").strip()
    try:
        a, b = int(t[0:4]), int(t[5:9])
    except (ValueError, IndexError):
        return True
    ma, mb = a // 100 * 60 + a % 100, b // 100 * 60 + b % 100
    m = now.hour * 60 + now.minute
    on = ma <= m < mb if ma < mb else (m >= ma or m < mb) if ma != mb else True
    if not on:
        return False
    ds = _days(days)
    if ds is None:
        return True
    # über Mitternacht: nach 00:00 gilt der Tag, an dem die Sendung begann
    wd = now.isoweekday()
    if ma > mb and m < mb:
        wd = (wd - 2) % 7 + 1
    return wd in ds


def find_stations(freq_khz, stations, now=None, tol_khz=1.0, only_active=True):
    """Die Sender einer Frequenz: stations ist eine Liste von dicts mit 'khz', 'time', 'days', 'station' (weitere Felder bleiben).
    Sortiert: laufende zuerst, dann nach Frequenzabstand."""
    hits = []
    for st in stations:
        try:
            d = abs(float(st["khz"]) - freq_khz)
        except (KeyError, ValueError, TypeError):
            continue
        if d > tol_khz:
            continue
        on = active_now(st.get("time", ""), st.get("days", ""), now)
        if only_active and not on:
            continue
        hits.append((0 if on else 1, d, st))
    hits.sort(key=lambda h: (h[0], h[1]))
    return [h[2] for h in hits]


def load_eibi(path):
    """Eine EiBi-CSV (z. B. sked-b26.csv, ';'-getrennt, Kopfzeile kHz;Time(UTC);Days;ITU;Station;...) als Liste von dicts."""
    out = []
    with open(path, encoding="latin-1", newline="") as f:
        r = csv.reader(f, delimiter=";")
        head = next(r, None)
        if not head:
            return out
        for row in r:
            if len(row) < 5:
                continue
            try:
                khz = float(row[0].replace(",", "."))
            except ValueError:
                continue
            out.append({"khz": khz, "time": row[1], "days": row[2], "itu": row[3], "station": row[4],
                        "lang": row[5] if len(row) > 5 else "", "target": row[6] if len(row) > 6 else "",
                        "remarks": row[7] if len(row) > 7 else ""})
    return out


if __name__ == "__main__":   # kleiner Test von Hand: python signalwerk_kopplung.py [eibi.csv]
    import sys
    stations = load_eibi(sys.argv[1]) if len(sys.argv) > 1 else []

    def show(hz, mode):
        hits = find_stations(hz / 1000.0, stations)
        print(time.strftime("%H:%M:%S"), "%.1f kHz %s" % (hz / 1000.0, mode), "->", ", ".join(s["station"] for s in hits[:3]) or "kein Sender in der Liste")

    link = SignalwerkLink(on_change=show, on_state=lambda ok, t: print(t))
    link.start()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        link.stop()
