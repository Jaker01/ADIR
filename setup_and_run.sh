#!/usr/bin/env bash
# ============================================================
# solucion_robot — setup_and_run.sh
# ------------------------------------------------------------
# Instala dependencias, compila el paquete y permite lanzar
# cualquiera de los 3 modos.
#
# Uso:
#   ./setup_and_run.sh deps        # instala dependencias (apt)
#   ./setup_and_run.sh build       # copia a ~/ros2_ws y compila
#   ./setup_and_run.sh svg PLANO.svg [ANCHO_M]   # genera waypoints
#   ./setup_and_run.sh rviz        # MODO 2: RViz
#   ./setup_and_run.sh gazebo      # MODO 3: Ignition Gazebo
#   ./setup_and_run.sh hardware [/dev/ttyUSB0]   # MODO 1: físico
# ============================================================
set -e

ROS_DISTRO="${ROS_DISTRO:-humble}"
WS="${WS:-$HOME/ros2_ws}"
PKG="solucion_robot"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source "/opt/ros/${ROS_DISTRO}/setup.bash" 2>/dev/null || true

case "$1" in

  deps)
    echo ">> Instalando dependencias para ROS 2 ${ROS_DISTRO} + Ignition Fortress..."
    sudo apt update
    sudo apt install -y \
      ros-${ROS_DISTRO}-robot-state-publisher \
      ros-${ROS_DISTRO}-joint-state-publisher \
      ros-${ROS_DISTRO}-xacro \
      ros-${ROS_DISTRO}-rviz2 \
      ros-${ROS_DISTRO}-ros-gz-sim \
      ros-${ROS_DISTRO}-ros-gz-bridge \
      ros-${ROS_DISTRO}-tf2-ros \
      python3-colcon-common-extensions
    # micro-ROS agent (para el modo hardware)
    sudo apt install -y ros-${ROS_DISTRO}-micro-ros-agent || \
      echo "   (micro_ros_agent: instálalo desde fuente si no está en apt)"
    # Conversor SVG
    pip3 install --user svgpathtools numpy
    echo ">> Dependencias listas."
    ;;

  build)
    echo ">> Copiando paquete a ${WS}/src/${PKG} y compilando..."
    mkdir -p "${WS}/src"
    rm -rf "${WS}/src/${PKG}"
    cp -r "${SCRIPT_DIR}" "${WS}/src/${PKG}"
    cd "${WS}"
    colcon build --packages-select ${PKG} --symlink-install
    echo ">> Compilado. Recuerda: source ${WS}/install/setup.bash"
    ;;

  svg)
    SVG="$2"; ANCHO="${3:-1.0}"
    [ -z "$SVG" ] && { echo "Uso: $0 svg PLANO.svg [ANCHO_M]"; exit 1; }
    echo ">> Convirtiendo ${SVG} (ancho ${ANCHO} m) -> waypoints.json"
    python3 "${SCRIPT_DIR}/scripts/svg_to_waypoints.py" "$SVG" \
      --width_m "$ANCHO" --output "${SCRIPT_DIR}/config/waypoints.json"
    echo ">> Si ya compilaste, vuelve a 'build' para copiar el waypoints.json."
    ;;

  rviz)
    source "${WS}/install/setup.bash"
    echo ">> MODO 2: RViz (cinemático)"
    ros2 launch ${PKG} display_rviz.launch.py
    ;;

  gazebo)
    source "${WS}/install/setup.bash"
    echo ">> MODO 3: Ignition Gazebo Fortress"
    ros2 launch ${PKG} gazebo_ignition.launch.py
    ;;

  hardware)
    source "${WS}/install/setup.bash"
    DEV="${2:-/dev/ttyUSB0}"
    echo ">> MODO 1: Hardware real (ESP32) en ${DEV}"
    ros2 launch ${PKG} hardware.launch.py serial_device:=${DEV}
    ;;

  *)
    echo "Uso: $0 {deps|build|svg|rviz|gazebo|hardware}"
    echo "  deps                      Instala dependencias"
    echo "  build                     Compila en ~/ros2_ws"
    echo "  svg PLANO.svg [ANCHO_M]    Genera waypoints desde un SVG"
    echo "  rviz                       MODO 2: visualización RViz"
    echo "  gazebo                     MODO 3: simulación Ignition"
    echo "  hardware [/dev/ttyUSB0]    MODO 1: robot físico"
    exit 1
    ;;
esac
