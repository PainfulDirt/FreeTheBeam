#!/bin/sh
# Install the k1-lidar service on a helper computer (Debian / DietPi /
# Raspberry Pi OS). Run from a checkout of this repo, as root:
#   sh helper/install.sh PRINTER_IP
# The service runs as the unprivileged user k1lidar (group k1lidar) and
# writes only /var/lib/k1-lidar (camera photos, scans, reports). Only
# PRINTER_IP may connect to it.
set -e
if [ -z "$1" ]; then
    echo "usage: sh helper/install.sh PRINTER_IP" >&2
    exit 1
fi
R=$(cd "$(dirname "$0")/.." && pwd)
# the service user and its group (add your own user to the group to read
# the reports in /var/lib/k1-lidar)
getent group k1lidar > /dev/null 2>&1 || groupadd --system k1lidar
id k1lidar > /dev/null 2>&1 ||
    useradd --system --gid k1lidar --home-dir /var/lib/k1-lidar \
        --no-create-home --shell /usr/sbin/nologin k1lidar
mkdir -p /opt/k1-lidar /var/lib/k1-lidar
# (an older install ran the service as root: its files change owner)
chown -R k1lidar:k1lidar /var/lib/k1-lidar
chmod 0750 /var/lib/k1-lidar
# the service, the camera/PA/flow modules it imports, the trend page
# renderer (lidar_trend.py: /var/lib/k1-lidar/trend.html, mode 0640) and the
# shared analysis (lidar.py imports lidar_checks.py)
cp "$R/klipper/lidar.py" "$R/klipper/lidar_checks.py" "$R"/helper/lidar_*.py \
    /opt/k1-lidar/
for m in lidar.py lidar_checks.py lidar_service.py lidar_camera.py \
        lidar_pa_flow.py lidar_bands.py lidar_trend.py lidar_xycheck.py; do
    [ -f "/opt/k1-lidar/$m" ] || { echo "install.sh: missing /opt/k1-lidar/$m" >&2; exit 1; }
done
# the camera calibrations and the PA / flow analysis (numpy + PIL)
python3 -c "import numpy, PIL" 2> /dev/null || echo "install.sh: the camera" \
    "and flow calibrations need numpy and PIL: apt install python3-numpy" \
    "python3-pil (scans and meshes work without them)" >&2
sed "s/PRINTER_IP/$1/g" "$R/helper/k1-lidar.service" > /etc/systemd/system/k1-lidar.service
systemctl daemon-reload
systemctl enable k1-lidar
# restart, so a re-install after an update runs the new code
systemctl restart k1-lidar
systemctl --no-pager status k1-lidar | head -5
