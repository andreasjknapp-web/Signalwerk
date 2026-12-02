#!/bin/sh
# Signalwerk Radio-Pi einrichten (auf dem Raspberry Pi, mit sudo): RTL-SDR-Blog-Treiber (für den V4, mit Bias-T über rtl_tcp),
# Fernseh-Treiber sperren, rtl_tcp als Dienst auf Port 1234. Danach in Signalwerk: SDR-Modul -> Quelle rtl_tcp -> „Radio-Pi eintragen“.
set -e
if [ "$(id -u)" != "0" ]; then echo "Bitte mit sudo starten: sudo sh install.sh"; exit 1; fi

echo "== Pakete"
apt-get update
apt-get install -y libusb-1.0-0-dev git cmake pkg-config build-essential

echo "== alten Treiber entfernen"
apt-get purge -y '^librtlsdr' || true
rm -rf /usr/lib/librtlsdr* /usr/include/rtl-sdr* /usr/local/lib/librtlsdr* /usr/local/include/rtl-sdr* /usr/local/include/rtl_* /usr/local/bin/rtl_*

echo "== RTL-SDR-Blog-Treiber bauen (dauert auf dem Pi 3 einige Minuten)"
tmp=$(mktemp -d)
git clone --depth 1 https://github.com/rtlsdrblog/rtl-sdr-blog "$tmp/rtl-sdr-blog"
mkdir "$tmp/rtl-sdr-blog/build"
cd "$tmp/rtl-sdr-blog/build"
cmake ../ -DINSTALL_UDEV_RULES=ON
make -j2
make install
cp ../rtl-sdr.rules /etc/udev/rules.d/
ldconfig
cd /
rm -rf "$tmp"

echo "== Fernseh-Treiber sperren"
echo 'blacklist dvb_usb_rtl28xxu' > /etc/modprobe.d/blacklist-dvb_usb_rtl28xxu.conf
modprobe -r dvb_usb_rtl28xxu 2>/dev/null || true

echo "== rtl_tcp als Dienst"
cat > /etc/systemd/system/rtl_tcp.service <<'UNIT'
[Unit]
Description=rtl_tcp für Signalwerk (Radio-Pi)
After=network-online.target
Wants=network-online.target

[Service]
ExecStart=/usr/local/bin/rtl_tcp -a 0.0.0.0 -p 1234
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable rtl_tcp
systemctl stop rtl_tcp 2>/dev/null || true

echo
# the check before the service takes the stick (only one program can use it)
if /usr/local/bin/rtl_test -t 2>&1 | grep -q "Found"; then
  /usr/local/bin/rtl_test -t 2>&1 | grep -E "Found|Blog|tuner" | head -3
  systemctl start rtl_tcp
else
  echo "Hinweis: Stick noch nicht gefunden – einmal neu starten (sudo reboot); rtl_tcp startet dann von selbst."
fi
echo "Fertig. In Signalwerk: SDR-Modul, Quelle „rtl_tcp“, Knopf „Radio-Pi eintragen“ (radio-pi.local:1234)."
