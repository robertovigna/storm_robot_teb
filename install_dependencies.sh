#!/bin/bash
# install_dependencies.sh — Installa tutte le dipendenze necessarie per
# compilare ed eseguire il progetto STORM su Ubuntu 22.04 + ROS 2 Humble.
#
# Uso: bash install_dependencies.sh

set -e

echo "============================================"
echo "  STORM project — dependency installer"
echo "============================================"
echo ""

# Verifica che siamo su Ubuntu 22.04
if ! grep -q "22.04" /etc/os-release; then
    echo "ATTENZIONE: questo script e' testato solo su Ubuntu 22.04."
    echo "Continuo lo stesso (Ctrl+C per annullare)..."
    sleep 3
fi

# Verifica che ROS 2 Humble sia installato
if [ ! -d "/opt/ros/humble" ]; then
    echo "ERRORE: ROS 2 Humble non trovato in /opt/ros/humble."
    echo "Installa prima ROS 2 Humble: https://docs.ros.org/en/humble/Installation.html"
    exit 1
fi

echo "[1/3] Installing apt dependencies..."
sudo apt update
sudo apt install -y \
    ros-humble-nav2-bringup \
    ros-humble-nav2-rviz-plugins \
    ros-humble-ros-gz-sim \
    ros-humble-ros-gz-bridge \
    ros-humble-xacro \
    python3-colcon-common-extensions \
    python3-yaml \
    git

echo ""
echo "[2/3] Building teb_local_planner from source..."
TEB_WS="$HOME/teb_ws"
if [ -d "$TEB_WS/install/teb_local_planner" ]; then
    echo "  teb_local_planner gia' presente in $TEB_WS, skip."
else
    mkdir -p "$TEB_WS/src"
    cd "$TEB_WS/src"
    if [ ! -d "teb_local_planner" ]; then
        git clone --branch humble-devel https://github.com/rst-tu-dortmund/teb_local_planner.git
    fi
    cd "$TEB_WS"
    source /opt/ros/humble/setup.bash
    rosdep install --from-paths src --ignore-src -r -y || true
    colcon build --symlink-install
fi

echo ""
echo "[3/3] Done!"
echo ""
echo "============================================"
echo "  Setup completato!"
echo "============================================"
echo ""
echo "Per usare il workspace STORM, in ogni nuovo terminale:"
echo ""
echo "  source /opt/ros/humble/setup.bash"
echo "  source ~/teb_ws/install/setup.bash"
echo "  cd <path-al-progetto>/storm_robot"
echo "  source install/setup.bash"
echo ""
echo "Poi compila il progetto STORM:"
echo "  colcon build --symlink-install"
echo ""
echo "E lancialo:"
echo "  ros2 launch storm_navigation full_stack.launch.py"
echo ""
