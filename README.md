<<<<<<< HEAD
# solucion_robot

Robot móvil diferencial autónomo de **replanteo arquitectónico**: dibuja
planos SVG en el suelo con un marcador (Sharpie) accionado por un servo.
Stack completo en **ROS 2 Humble** con tres modos de funcionamiento.

## Modos

| Modo | Launch | Odometría | Físicas |
|------|--------|-----------|---------|
| 1. Hardware real | `hardware.launch.py` | `odom_fusion.py` (encoders + IMU del ESP32) | — |
| 2. RViz | `display_rviz.launch.py` | `rviz_simulator.py` (cinemático) | No |
| 3. Gazebo | `gazebo_ignition.launch.py` | plugin DiffDrive (Ignition) | Sí (Fortress) |

Los tres comparten el mismo `drawing_controller.py`, que solo usa `/odom`
y `/cmd_vel`, por lo que el algoritmo de dibujo es idéntico en simulación
y en el robot real.

## Hardware

- **MCU:** ESP32 (micro-ROS, serial o WiFi)
- **Driver motores:** TB6612FNG
- **Tracción:** 2× N20 con encoder de cuadratura
- **Marcador:** 1 servo (sube/baja el Sharpie)
- **IMU:** MPU6050 (I2C)
- **Distancia:** Sharp GP2Y0E03 (I2C, no analógico)

Cinemática (medida del modelo real de SolidWorks):
separación de ruedas **0.0992 m**, radio de rueda **0.0325 m** (ajusta tras
calibrar con los encoders).

## Cableado ESP32 (ver `firmware_esp32/src/config.h`)

| Función | Pin ESP32 |
|---------|-----------|
| TB6612 AIN1 / AIN2 / PWMA (izq) | 12 / 14 / 13 |
| TB6612 BIN1 / BIN2 / PWMB (der) | 17 / 16 / 25 |
| TB6612 STBY | 27 |
| Encoder IZQ A / B | 34 / 35 |
| Encoder DER A / B | 32 / 33 |
| Servo marcador | 26 |
| I2C SDA / SCL (MPU6050 + Sharp) | 21 / 22 |

> Nota: si tu placa usaba antes un DRV8871 (2 pines/motor), el TB6612FNG
> necesita 3 pines/motor. Se reutilizaron tus pines de dirección y se
> añadieron los PWM. Ajusta `config.h` a tu cableado real.

## Topics

| Topic | Tipo | Dirección |
|-------|------|-----------|
| `/cmd_vel` | geometry_msgs/Twist | -> robot |
| `/odom` | nav_msgs/Odometry | <- robot |
| `/imu/data` | sensor_msgs/Imu | <- robot |
| `/sharp/range` | sensor_msgs/Range | <- robot |
| `/wheel_ticks` | std_msgs/Int32MultiArray | <- ESP32 (solo físico) |
| `/pen_state` | std_msgs/Bool | -> servo (físico) |
| `/pen_position` | std_msgs/Float64 | -> servo (Gazebo) |
| `/drawn_path` | visualization_msgs/Marker | visualización |

## Uso rápido

```bash
chmod +x setup_and_run.sh
./setup_and_run.sh deps                 # dependencias
./setup_and_run.sh build                # compila en ~/ros2_ws
./setup_and_run.sh svg plano.svg 1.5    # SVG -> waypoints (1.5 m de ancho)
./setup_and_run.sh build                # recopia el waypoints.json
# Elige un modo:
./setup_and_run.sh rviz
./setup_and_run.sh gazebo
./setup_and_run.sh hardware /dev/ttyUSB0
```

## Firmware ESP32

En `firmware_esp32/` (PlatformIO):

```bash
cd firmware_esp32
pio run --target upload      # flashea el ESP32
```

Luego, en el PC, el `micro_ros_agent` (lanzado por `hardware.launch.py`)
conecta el ESP32 a la red ROS 2.

## Estructura

```
solucion_robot/
├── urdf/         solucion_robot.urdf.xacro (+ properties, body, gazebo)
├── meshes/       STL reales del modelo SolidWorks
├── launch/       hardware / display_rviz / gazebo_ignition
├── worlds/       drawing_world.sdf (Ignition)
├── config/       ign_bridge.yaml, waypoints.json
├── rviz/         drawing.rviz
├── scripts/      drawing_controller, rviz_simulator, odom_fusion,
│                 svg_to_waypoints, scan_to_range
└── firmware_esp32/  main.cpp, motors, sensors, config.h, platformio.ini
```
=======
# ADIR
Drawing robot on ROS2 Rviz and Gazebo
>>>>>>> 690edc4329e45269d800057e701e7f76c7550fa4
