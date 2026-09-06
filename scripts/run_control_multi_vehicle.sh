#!/bin/bash

DOCKER_EXEC_ARGS="-i"
if [ -t 0 ] && [ -t 1 ]; then
    DOCKER_EXEC_ARGS="-it"
fi

docker exec ${DOCKER_EXEC_ARGS} -u user realgazebo bash -c "source /opt/ros/jazzy/setup.bash && source /home/user/realgazebo/RealGazebo-ROS2/install/setup.bash && ros2 launch realgazebo control_multi_vehicle.launch.py"
