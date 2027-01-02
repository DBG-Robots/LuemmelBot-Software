# luemmelbot_nav

SLAM und Autopilot für die RMRC-Bahnen. Das Paket läuft gleich in [LuemmelBot-Sim](https://github.com/DBG-Robots/LuemmelBot-Sim) und auf dem Roboter.

## Bauen

Das Paket liegt in einem Unterordner, colcon findet es nur über einen Link im Workspace. Die Bahngeometrie kommt aus `luemmelbot_sim` (reines Python, Gazebo ist dafür nicht nötig).

```bash
git clone https://github.com/DBG-Robots/LuemmelBot-Sim.git ~/ros2_ws/src/luemmelbot_sim
ln -s ~/LuemmelBot-Software/luemmelbot_nav ~/ros2_ws/src/luemmelbot_nav
cd ~/ros2_ws && colcon build --packages-select luemmelbot_sim luemmelbot_nav
```

## Schnittstelle

| Was | Simulation | Roboter |
|---|---|---|
| Punktwolke (PointCloud2) | `/lidar/points` | `/livox/lidar` |
| IMU mit Lage | `/imu` | `/luemmelbot/imu` |
| Rad-Odometrie (TF) | `wheel_odom` → `base_link` | `odom` → `base_link` |
| Fahrbefehl | `/cmd_vel` | `/luemmelbot/cmd_vel` |

## Bahn vorher abfahren

Einmal mit SLAM durch die ganze Bahn fahren, dann die Bahndatei schreiben:

```bash
ros2 run luemmelbot_nav bahn_erkennen.py labyrinth -o labyrinth.yaml
```

Sie enthält die Startlage, beim Labyrinth die Stellung der Trennwände und den `bereich` der Bahn (x0, y0, x1, y1 in Metern). LiDAR-Punkte außerhalb davon werden verworfen, Zuschauer neben der Bahn kommen also nicht ins SLAM. Der Bereich lässt sich in der Datei von Hand ändern. Zum Wettbewerbslauf den Roboter wieder dort hinstellen, wo das Abfahren begonnen hat, und die Datei mitgeben:

```bash
ros2 launch luemmelbot_nav nav.launch.py bahn_datei:=labyrinth.yaml
```

## Starten

Simulation:

```bash
ros2 launch luemmelbot_sim sim.launch.py course:=k_rails slam:=true
```

Roboter, Antrieb freigegeben und Livox-Treiber mit PointCloud2:

```bash
ros2 launch luemmelbot_nav nav.launch.py course:=k_rails cloud_topic:=/livox/lidar imu_topic:=/luemmelbot/imu wheel_frame:=odom cmd_topic:=/luemmelbot/cmd_vel lidar_frame:=livox_frame
```

Mit `odom_topic:=/odom` kommt die Bewegungsschätzung aus dem Weg der Räder und der Drehung des Gyros. Dann darf der Treiber selbst kein TF `odom -> base_link` senden. In der Simulation ist das so eingestellt.

Der Roboter steht dabei in der Startlage der Bahn. Losfahren und anhalten:

```bash
ros2 service call /autopilot/start std_srvs/srv/Trigger
ros2 service call /autopilot/stop std_srvs/srv/Trigger
```

Auf dem echten Roboter wurde das Paket noch nicht getestet.
