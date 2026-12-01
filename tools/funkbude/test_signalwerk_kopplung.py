# SPDX-License-Identifier: GPL-3.0-or-later
# Tests für signalwerk_kopplung.py: gegen einen nachgebildeten rigctl-Server mit Signalwerks Antworten (oder, mit SW_RIGCTL_PORT,
# gegen das echte Signalwerk) und die EiBi-Zeitlogik.  python -m unittest test_signalwerk_kopplung -v
import datetime as dt
import os
import socket
import threading
import time
import unittest

from signalwerk_kopplung import SignalwerkLink, active_now, find_stations


class FakeSignalwerk:
    """Antwortet wie app/core/rigctl.cpp: f, F, m, M."""

    def __init__(self):
        self.freq, self.mode, self.pb = 6070000, "AM", 6000
        self.s = socket.socket()
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.s.bind(("127.0.0.1", 0))
        self.s.listen(2)
        self.port = self.s.getsockname()[1]
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        while True:
            try:
                c, _ = self.s.accept()
            except OSError:
                return
            threading.Thread(target=self.client, args=(c,), daemon=True).start()

    def client(self, c):
        f = c.makefile("rwb")
        for raw in f:
            line = raw.decode().strip()
            if line == "f":
                out = "%d\n" % self.freq
            elif line.startswith("F "):
                self.freq = int(float(line[2:])); out = "RPRT 0\n"
            elif line == "m":
                out = "%s\n%d\n" % (self.mode, self.pb)
            elif line.startswith("M "):
                p = line.split(); self.mode = p[1]; out = "RPRT 0\n"
            else:
                out = "RPRT -11\n"
            f.write(out.encode()); f.flush()

    def close(self):
        self.s.close()


class LinkTest(unittest.TestCase):
    def test_follow_and_tune(self):
        port = int(os.environ.get("SW_RIGCTL_PORT", "0"))
        fake = None if port else FakeSignalwerk()
        port = port or fake.port
        seen = []
        link = SignalwerkLink(port=port, interval=0.1, on_change=lambda hz, m: seen.append((hz, m)))
        link.start()
        for _ in range(50):
            if seen:
                break
            time.sleep(0.05)
        self.assertTrue(link.connected)
        self.assertTrue(seen, "keine erste Meldung")
        self.assertTrue(link.tune(9420000, "AM"))
        for _ in range(50):
            if seen[-1][0] == 9420000:
                break
            time.sleep(0.05)
        self.assertEqual(seen[-1], (9420000, "AM"))
        if fake:   # eine Änderung in Signalwerk kommt an
            fake.freq = 15770000
            for _ in range(50):
                if seen[-1][0] == 15770000:
                    break
                time.sleep(0.05)
            self.assertEqual(seen[-1][0], 15770000)
            fake.close()
        link.stop()

    def test_unreachable(self):
        states = []
        link = SignalwerkLink(port=1, interval=0.1, on_state=lambda ok, t: states.append(ok))
        self.assertFalse(link.tune(6000000))
        link.stop()


class EibiTest(unittest.TestCase):
    MON_0700 = dt.datetime(2026, 11, 30, 7, 0, tzinfo=dt.timezone.utc)   # Montag
    SUN_2330 = dt.datetime(2026, 12, 6, 23, 30, tzinfo=dt.timezone.utc)  # Sonntag
    MON_0030 = dt.datetime(2026, 12, 7, 0, 30, tzinfo=dt.timezone.utc)   # Montag, kurz nach Mitternacht

    def test_times(self):
        self.assertTrue(active_now("0600-0800", "", self.MON_0700))
        self.assertFalse(active_now("0800-0900", "", self.MON_0700))
        self.assertTrue(active_now("0000-2400", "", self.MON_0700))
        self.assertTrue(active_now("2300-0100", "Su", self.SUN_2330))
        self.assertTrue(active_now("2300-0100", "Su", self.MON_0030))   # begann am Sonntag
        self.assertFalse(active_now("2300-0100", "Mo", self.MON_0030))

    def test_days(self):
        self.assertTrue(active_now("0600-0800", "Mo-Fr", self.MON_0700))
        self.assertFalse(active_now("0600-0800", "Sa/Su", self.MON_0700))
        self.assertTrue(active_now("0600-0800", "1245", self.MON_0700))
        self.assertFalse(active_now("0600-0800", "2345", self.MON_0700))
        self.assertTrue(active_now("0600-0800", "Fr-Mo", self.MON_0700))
        self.assertTrue(active_now("0600-0800", "irr", self.MON_0700))   # unbekannt: zeigen

    def test_find(self):
        st = [{"khz": 6070, "time": "0000-2400", "days": "", "station": "Channel 292"},
              {"khz": 6070.5, "time": "0800-0900", "days": "", "station": "Später"},
              {"khz": 6075, "time": "0000-2400", "days": "", "station": "DW"},
              {"khz": 6069.5, "time": "0600-0800", "days": "", "station": "Nah"}]
        names = [s["station"] for s in find_stations(6070.0, st, self.MON_0700)]
        self.assertEqual(names, ["Channel 292", "Nah"])
        names = [s["station"] for s in find_stations(6070.0, st, self.MON_0700, only_active=False)]
        self.assertEqual(names, ["Channel 292", "Nah", "Später"])


if __name__ == "__main__":
    unittest.main()
