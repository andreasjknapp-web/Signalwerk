#!/bin/sh
# Signalwerk Pi-Helfer einrichten (auf dem Raspberry Pi, mit sudo): rtl_433 dazu, Helfer als Dienst.
# readsb muss schon laufen (Anleitung „ADS-B-Empfänger mit dem Raspberry Pi“).
set -e
apt-get update
apt-get install -y rtl-433 python3
install -m 755 signalwerk-pi.py /usr/local/bin/signalwerk-pi.py
install -m 644 signalwerk-pi.service /etc/systemd/system/signalwerk-pi.service
systemctl daemon-reload
systemctl enable --now signalwerk-pi.service
echo "Fertig. In Signalwerk beim ADS-B- oder Sensoren-Modul unter „Pi-Empfänger“ die Adresse dieses Pi eintragen."
