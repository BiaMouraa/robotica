#!/usr/bin/env bash
# Ambiente WSL sem sudo (Práticas 05.1 e 05.2): carregue este arquivo com
# "source" antes de usar colcon ou ros2 launch. Ele acrescenta ao ambiente
# do ROS 2 o overlay em ~/ros_overlay, onde os demais scripts extraem os
# pacotes que não puderam ser instalados com apt.
set +u
source /opt/ros/humble/setup.bash
# Overlay extraído sem sudo (robot_localization, slam_toolbox e dependências).

OVERLAY="$HOME/ros_overlay/opt/ros/humble"
export AMENT_PREFIX_PATH="$OVERLAY:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$OVERLAY:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$OVERLAY/lib:$HOME/ros_overlay/usr/lib:$HOME/ros_overlay/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
export PATH="$OVERLAY/bin:${PATH:-}"

if [ -d "$OVERLAY/local/lib/python3.10/dist-packages" ]; then
  export PYTHONPATH="$OVERLAY/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
fi
if [ -d "$OVERLAY/lib/python3.10/site-packages" ]; then
  export PYTHONPATH="$OVERLAY/lib/python3.10/site-packages:${PYTHONPATH:-}"
fi
