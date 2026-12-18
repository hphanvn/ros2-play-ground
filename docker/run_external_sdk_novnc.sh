#!/usr/bin/env bash
set -euo pipefail

rm -f /tmp/.X99-lock /tmp/.X11-unix/X99

Xvfb :99 -screen 0 1280x800x24 -ac +extension GLX +render -noreset >/tmp/xvfb.log 2>&1 &
for _ in $(seq 1 50); do
  if [ -S /tmp/.X11-unix/X99 ]; then
    break
  fi
  sleep 0.2
done

export DISPLAY=:99
export LIBGL_ALWAYS_SOFTWARE=1
export QT_X11_NO_MITSHM=1

VNC_AUTH_ARGS=(-nopw)
if [ -n "${VNC_PASSWORD:-}" ]; then
  x11vnc -storepasswd "$VNC_PASSWORD" /tmp/vnc.pass >/dev/null
  chmod 600 /tmp/vnc.pass
  VNC_AUTH_ARGS=(-rfbauth /tmp/vnc.pass)
fi

x11vnc -display :99 -forever -shared "${VNC_AUTH_ARGS[@]}" -rfbport 5900 -listen 127.0.0.1 -noxdamage >/tmp/x11vnc.log 2>&1 &
websockify --web /usr/share/novnc "${NOVNC_BIND_ADDR:-0.0.0.0}:6080" 127.0.0.1:5900 >/tmp/novnc.log 2>&1 &

set +u
source /opt/ros/jazzy/setup.bash
if [ -f /ros2_ws/install/setup.bash ]; then
  source /ros2_ws/install/setup.bash
fi
set -u

exec ros2 launch teleop_bringup sim_gazebo.launch.py gui:=false rviz:=true enable_external_sdk:=true "$@"
