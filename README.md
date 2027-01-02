# Eurobot 2027 - Software común entre el robot real y la simulación

## Visión
Conexión de la cámara y detección de arucos

Paquete oficial del lidar:
```bash
git clone https://github.com/Slamtec/sllidar_ros2.git
```

## Descripción
Modelos 3D y archivo robot_core.xacro (código común entre real y simulación configurable por una variable)

## Estratetiga
Máquina de estados

## Navegación
Nav2 y mapas  para movimiento autónomo

## Importante!!
Para la localización del robot hay que instalar el paquete localization de ROS:
Instalar poniendo esto en una terminal:
```bash
sudo apt update && sudo apt install -y ros-humble-robot-localization
```
