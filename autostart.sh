#!/bin/bash
# Starts pigpiod and the robot program when the Raspberry Pi starts.
#   ./autostart.sh on     switch it on (then reboot)
#   ./autostart.sh off    switch the robot program off again (pigpiod stays on)
# Run it as your normal user, without sudo.
set -e
WS="$(cd "$(dirname "$0")" && pwd)"
PROGRAM="$WS/install/ballbot/lib/ballbot/ballbot_combined_LQR"
UNITS="${UNITS:-/etc/systemd/system}"

if [ "$(id -u)" = 0 ] && [ -z "$TEST" ]; then
  echo "Run it without sudo: ./autostart.sh on"; exit 1
fi

case "$1" in
  on) ;;
  off)
    sudo systemctl disable --now ballbot.service
    echo "The robot program no longer starts by itself."
    exit 0 ;;
  *) echo "Use: ./autostart.sh on   or   ./autostart.sh off"; exit 1 ;;
esac

PIGPIOD="$(command -v pigpiod || ls /usr/local/bin/pigpiod /usr/bin/pigpiod 2>/dev/null | head -n 1 || true)"
[ -n "$PIGPIOD" ] || { echo "pigpiod was not found."; exit 1; }
[ -x "$PROGRAM" ] || { echo "Build the program first: colcon build --packages-select ballbot"; exit 1; }

# The groups that may use the IMU and the gamepad.
GROUPS_LINE=""
for g in i2c input; do
  if getent group "$g" > /dev/null; then GROUPS_LINE="$GROUPS_LINE $g"; fi
done

sudo tee "$UNITS/pigpiod.service" > /dev/null <<EOF
[Unit]
Description=pigpio daemon for the robot

[Service]
ExecStart=$PIGPIOD -g
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

sudo tee "$UNITS/ballbot.service" > /dev/null <<EOF
[Unit]
Description=Ballbot (the motors stay off until Options is pressed)
Wants=pigpiod.service
After=pigpiod.service
StartLimitIntervalSec=0

[Service]
User=$(id -un)
SupplementaryGroups=$GROUPS_LINE
Environment=ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash" && exec "$PROGRAM"'
KillSignal=SIGINT
TimeoutStopSec=10
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable pigpiod.service ballbot.service
echo "Done. Restart the Raspberry Pi now: sudo reboot"
