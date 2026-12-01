# Funkbude ↔ Signalwerk koppeln

Signalwerk verhält sich für andere Programme wie ein Funkgerät („Hamlib NET rigctl“). Die Funkbude kann damit

1. **anzeigen, welcher Sender gerade läuft:** Signalwerk wird jede Sekunde nach der Frequenz gefragt, die Funkbude sucht den Sender
   in ihrer EiBi-Liste (Frequenz ±1 kHz, Sendezeit UTC, Wochentage) und markiert ihn;
2. **Signalwerk abstimmen:** ein Sender in der Funkbude angeklickt → Signalwerk springt auf die Frequenz (und die Betriebsart).

## 1. In Signalwerk

Einstellungen → **rigctl-Server** einschalten (Port 4532). In der Kette muss ein Allgemeiner Empfänger oder ein SDR-Modul sein.

Die Funkbude steuert ihr SDR schon über rigctl. Läuft Signalwerk statt SDR++, ist in der Funkbude nichts weiter einzustellen:
Adresse `127.0.0.1`, Port `4532` – Klicken auf einen Sender stimmt dann Signalwerk ab. (SDR++ und Signalwerk nicht gleichzeitig mit
rigctl auf Port 4532 laufen lassen.)

## 2. In der Funkbude: die Anzeige „läuft gerade“

`signalwerk_kopplung.py` neben `funkbude.py` legen. In `funkbude.py`, wo das Hauptfenster aufgebaut wird (dort, wo `root` und die
Senderliste bekannt sind):

```python
from signalwerk_kopplung import SignalwerkLink, attach_tk, find_stations

def signalwerk_frequenz(hz, mode):
    treffer = find_stations(hz / 1000.0, SENDERLISTE)          # SENDERLISTE: dicts mit khz, time, days, station
    if treffer:
        markiere_sender(treffer[0])                              # Zeile in der Tabelle hervorheben / Detailfeld füllen
    statuszeile.config(text="Signalwerk: %.1f kHz %s – %s" % (hz / 1000.0, mode, treffer[0]["station"] if treffer else "kein Sender in der Liste"))

signalwerk = SignalwerkLink()                                    # 127.0.0.1:4532
attach_tk(root, signalwerk, signalwerk_frequenz, lambda ok, text: statuszeile.config(text=text))
```

Ein Sender anklicken → Signalwerk abstimmen (falls die Funkbude das nicht schon über ihre SDR-Steuerung tut):

```python
signalwerk.tune(sender["khz"] * 1000, "AM")
```

Die Senderliste kann auch direkt aus einer EiBi-Datei kommen: `SENDERLISTE = load_eibi("sked-b26.csv")`.

## Ausprobieren ohne Funkbude

```
python signalwerk_kopplung.py sked-b26.csv
```

zeigt bei jedem Frequenzwechsel in Signalwerk die laufenden Sender an. Tests: `python -m unittest test_signalwerk_kopplung -v`.
