# Guía de Simulación de 4 Vehículos en F1Tenth (`f1tenth_gym_ros`)

Esta guía describe los pasos necesarios para pasar de la prueba de evasión de obstáculos con **2 vehículos** (`EGO` y `OPP`) a la simulación completa con **4 vehículos** (`EGO` rápido y 3 oponentes lentos: `OPP`, `OPP2` y `OPP3`), asumiendo que los archivos del paquete (`gym_bridge.py`, `gym_bridge_launch.py`, `sim.yaml` y los `.xacro`) ya cuentan con las modificaciones aplicadas.

---

## 1. Cambiar la configuración a 4 agentes (`sim.yaml`)

Si vienes de probar el escenario de 2 carros, abre el archivo de configuración `sim.yaml` (ubicado en `~/f1tenth_ws/src/f1tenth_gym_ros/config/sim.yaml`) y verifica los siguientes parámetros:

### 1.1. Reemplazar Archivos de Fábrica para Habilitar 4 Vehículos

Una vez que hayas verificado la simulación base, copia los archivos modificados de este repositorio sobre los archivos originales de `f1tenth_gym_ros` para habilitar el soporte de 4 vehículos (`EGO` rápido y 3 oponentes lentos `OPP`, `OPP2` y `OPP3`), sus modelos 3D en RViz y la configuración visual:

```bash
REPO_DIR=~/f1tenth_ws/src/Follow-the-gap-Avoid-obstacle---F1_YP
GYM_ROS_DIR=~/f1tenth_ws/src/f1tenth_gym_ros

# 1. Reemplazar configuración de simulación, launch, RViz y modelos XACRO extra
cp "$REPO_DIR/config/sim.yaml" "$GYM_ROS_DIR/config/sim.yaml"
cp "$REPO_DIR/launch/gym_bridge_launch.py" "$GYM_ROS_DIR/launch/gym_bridge_launch.py"
cp "$REPO_DIR/launch/gym_bridge.rviz" "$GYM_ROS_DIR/launch/gym_bridge.rviz"
cp "$REPO_DIR/launch/opp2_racecar.xacro" "$GYM_ROS_DIR/launch/opp2_racecar.xacro"
cp "$REPO_DIR/launch/opp3_racecar.xacro" "$GYM_ROS_DIR/launch/opp3_racecar.xacro"

# 2. Reemplazar gym_bridge.py en el paquete f1tenth_gym_ros
cp "$REPO_DIR/src/f1tenth_gym_ros/gym_bridge.py" "$GYM_ROS_DIR/f1tenth_gym_ros/gym_bridge.py"

# 3. Ajustar map_path y extensión en sim.yaml tras copiarlo
sed -i "s|map_path:.*|map_path: '/home/$USER/f1tenth_ws/src/f1tenth_gym_ros/maps/Catalunya_map'\vert{}g" "$GYM_ROS_DIR/config/sim.yaml"
sed -i "s|map_img_ext:.*|map_img_ext: '.png'|g" "$GYM_ROS_DIR/config/sim.yaml"

# 4. Recompilar el workspace para aplicar los cambios
source /opt/ros/humble/setup.bash
cd ~/f1tenth_ws
colcon build --symlink-install
source install/setup.bash

   ```

1. Cambia el número de agentes de `2` a `4`:
   ```yaml
   num_agent: 4

2. Confirma que las posiciones iniciales (`sx, sy, stheta`, `sx1, sy1, stheta1`, `sx2, sy2, stheta2` y `sx3, sy3, stheta3`) estén separadas dentro de la pista para evitar colisiones en el arranque.

---

## 2. Compilar y cargar el workspace

Siempre que modifiques `sim.yaml` o cualquiera de los archivos del paquete, recompila el espacio de trabajo antes de lanzar el simulador:

```bash
source /opt/ros/humble/setup.bash
cd ~/f1tenth_ws
colcon build --symlink-install
source install/setup.bash
```

---

## 3. Lanzar el entorno de simulación y RViz

En la **Terminal 1**, inicia el puente del simulador y RViz:

```bash
source /opt/ros/humble/setup.bash
cd ~/f1tenth_ws
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

---

## 4. Configurar visualización de los vehículos 3 y 4 en RViz (solo la primera vez)

Si RViz abre con la vista guardada de 2 carros, agrega los elementos visuales para `opp2` y `opp3`:

1. **Modelos 3D (`RobotModel`):**
   * Haz clic en **Add** (abajo a la izquierda) $\rightarrow$ **RobotModel** $\rightarrow$ **OK**.
   * Expande el nuevo `RobotModel` y en **Description Topic** selecciona `/opp2_robot_description`.
   * Repite el proceso agregando otro `RobotModel` con **Description Topic** en `/opp3_robot_description`.
2. **Sensores LiDAR (`LaserScan` - opcional):**
   * Haz clic en **Add** $\rightarrow$ **LaserScan** $\rightarrow$ **OK**, asigna el **Topic** `/opp2_scan`, ajusta **Size (m)** a `0.10` y cambia **Color Transformer** a `FlatColor` con un color distintivo.
   * Repite para `/opp3_scan`.
3. **Guardar configuración:**
   * Haz clic en **Save** (abajo a la derecha) o en **File** $\rightarrow$ **Save Config** para conservar esta vista en futuras ejecuciones.

---

## 5. Ejecutar los 4 controladores en terminales separadas

> **Importante:** El simulador avanza la física una vez que los 4 vehículos han publicado al menos un comando en su tópico `/drive`. Se recomienda lanzar primero los 3 vehículos lentos y por último `EGO`.

### Terminal 2 — `OPP` (Oponente lento 1)
```bash
source /opt/ros/humble/setup.bash
cd ~/f1tenth_ws
source install/setup.bash
python3 ~/f1tenth_ws/src/Follow-the-gap-Avoid-obstacle---F1_YP/src/controllers/controllers/obstacle_node.py --ros-args \
  -r __node:=opp_gap_node \
  -r /scan:=/opp_scan \
  -r /drive:=/opp_drive \
  -r /ego_racecar/odom:=/opp_racecar/odom \
  -p max_speed:=4.0 \
  -p car_label:=OPP
```

### Terminal 3 — `OPP2` (Oponente lento 2)
```bash
source /opt/ros/humble/setup.bash
cd ~/f1tenth_ws
source install/setup.bash
python3 ~/f1tenth_ws/src/Follow-the-gap-Avoid-obstacle---F1_YP/src/controllers/controllers/obstacle_node.py --ros-args \
  -r __node:=opp2_gap_node \
  -r /scan:=/opp2_scan \
  -r /drive:=/opp2_drive \
  -r /ego_racecar/odom:=/opp2_racecar/odom \
  -p max_speed:=3.6 \
  -p car_label:=OPP2
```

### Terminal 4 — `OPP3` (Oponente lento 3)
```bash
source /opt/ros/humble/setup.bash
cd ~/f1tenth_ws
source install/setup.bash
python3 ~/f1tenth_ws/src/Follow-the-gap-Avoid-obstacle---F1_YP/src/controllers/controllers/obstacle_node.py --ros-args \
  -r __node:=opp3_gap_node \
  -r /scan:=/opp3_scan \
  -r /drive:=/opp3_drive \
  -r /ego_racecar/odom:=/opp3_racecar/odom \
  -p max_speed:=4.2 \
  -p car_label:=OPP3
```

### Terminal 5 — `EGO` (Vehículo principal rápido)
```bash
source /opt/ros/humble/setup.bash
cd ~/f1tenth_ws
source install/setup.bash
python3 ~/f1tenth_ws/src/Follow-the-gap-Avoid-obstacle---F1_YP/src/controllers/controllers/obstacle_node.py --ros-args \
  -r __node:=ego_gap_node \
  -p max_speed:=11.0 \
  -p car_label:=EGO
```

---

## 6. Verificación rápida en caso de problemas

* **Los carros no avanzan:** verifica que las 4 terminales de los controladores estén activas sin errores; si falta alguno, `gym_bridge` queda en espera del cuarto comando de `drive`.
* **Colisión de nombres de nodo:** asegúrate de que cada terminal use un `__node:=...` distinto (`ego_gap_node`, `opp_gap_node`, `opp2_gap_node`, `opp3_gap_node`).
* **Volver a la prueba de 2 carros:** cambia `num_agent: 2` en `sim.yaml`, recompila con `colcon build --symlink-install` y lanza únicamente las terminales de `OPP` y `EGO`.

## 7. Video Demostracion de 4 carros con y sin obstaculos

Sin obstaculos
https://youtu.be/v7rUZEv5m1Y

Con obstaculos
https://youtu.be/2zwn8SHx9YU
