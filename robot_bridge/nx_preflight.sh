#!/usr/bin/env bash
echo "NX preflight"
hostname
for service in go2-rc-guard go2-dialogue; do
  printf "%s " "$service"
  systemctl --user is-active "$service"
  systemctl --user is-enabled "$service"
done
if test -e /tmp/go2_rc_takeover; then echo "RC takeover latched"; fi
ss -H -ltn | grep -E ':(4174|4175|4177) ' || true
command -v go2-tool || true
find "$HOME/go2-dialogue/shared" -maxdepth 5 -type f \( -name "lightnav_runner.py" -o -iname "*mppi*" -o -name "classic_move.py" -o -name "local_bev.py" -o -name "go2_tools.py" \) -print
lsusb | grep -Ei "realsense|D435" || true
ls /dev/video* 2>/dev/null || true
df -h /tmp
if test -r "$HOME/cyclonedds_ws/install/setup.bash"; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI="$(sed 's/eth0/eth10/g' "$HOME/cyclonedds_ws/cyclonedds.xml")"
  source "$HOME/cyclonedds_ws/install/setup.bash"
  timeout 8 ros2 topic list --no-daemon | grep -Ei 'depth|camera|odom|cloud|lowstate|sportmodestate|realsense' || true
fi
