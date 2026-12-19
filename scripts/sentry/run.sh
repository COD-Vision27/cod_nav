#!/bin/bash
set -e
cd ~/cod/cod_nav
source scripts/sentry/env.sh robot
if [[ $1 == driver ]]; then
  cd "$HOME"
  exec ./livox.sh
fi
case "$1" in
 preview) drive=false; topic=/preview/unused_velocity ;;
 start) drive=true; topic=aft_cmd_vel ;;
 *) exit 2 ;;
esac
source ~/ws_livox/install/setup.bash
source install/setup.bash
export SENTRY_VIEW="$PWD/scripts/sentry/view.py"
exec ros2 launch cod_bringup multiplenav_launch.py use_rviz:=false drive:="$drive" chassis_topic:="$topic"
