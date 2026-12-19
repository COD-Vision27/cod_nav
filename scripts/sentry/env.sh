source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=52 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE CYCLONEDDS_URI
export FASTRTPS_DEFAULT_PROFILES_FILE="$(dirname "$(realpath "${BASH_SOURCE[0]}")")/$1.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
# Keep the robot isolated when starting without the deployment cable.
if [[ $1 == robot ]] && ! ip -4 -o addr show | grep -q 'inet 192\.168\.50\.52/'; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE%/*}/loopback.xml"
  export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
fi
