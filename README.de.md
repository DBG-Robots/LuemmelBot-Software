[English](README.md) | **Deutsch**

# edu_drive_ros2 (Fork von DBG-Robots für den LümmelBot)

**Alles zur Software selbst (Installation, Einrichtung des Raspberry Pi, Parameter, Kinematik, Fehlersuche) steht im Original-Repository: [EduArt-Robotik/edu_drive_ros2](https://github.com/EduArt-Robotik/edu_drive_ros2).** Dieser Fork folgt ihm und ergänzt nur die unten genannten Änderungen.

Hardware, CAD und Dokumentation des Roboters: [LuemmelBot](https://github.com/DBG-Robots/LuemmelBot).

## Funktion

ROS-2-Treiber für die Motorcontroller, das Adapterboard und das Power-Management-Board von EduArt, angebunden über CAN. Er rechnet Geschwindigkeitsbefehle in Raddrehzahlen für Differential-, Skid-Steer- oder Mecanum-Roboter um und veröffentlicht Odometrie (mit tf), IMU-Daten und den Zustand der Boards.

| | |
|---|---|
| Eingang | `geometry_msgs/Twist` (Standard-Topic `vel/teleop`), `sensor_msgs/Joy` |
| Ausgang | Odometrie und tf, `imu`, `rpm`, `enabled`, `temperature`, `voltageAdapter`, `voltagePwrMgmt`, `currentPwrMgmt` |
| Services | `enable`, `reset_odometry` |
| Konfiguration | `parameter/edu_drive.yaml` (alle Parameter sind in der Original-README erklärt) |

```bash
ros2 launch edu_drive_ros2 edu_drive.launch.py
```

Nach dem Start ist der Antrieb deaktiviert, bis der Service `enable` aufgerufen wird.

## Änderungen in diesem Fork

Grundlage ist der Stand des Originals vom 07.12.2026.

- **Controller-Profile.** Die Joystick-Belegung ist ein Profil (Parameter `teleop.*`) statt fest eingebaut. `ros2 run edu_drive_ros2 setup_controller.py --name <name>` fordert zum Bewegen der Sticks und Drücken der Tasten auf und schreibt `~/.config/luemmelbot/controllers/<name>.yaml`. Die Launch-Datei lädt die in `EDU_CONTROLLER_PROFILE` genannte Datei, sonst `controllers/radiomaster.yaml`.
- **Geschwindigkeits-Topic.** `cmdVelTopic` legt das Topic für `Twist`-Befehle fest. Ein führender `/` macht es unabhängig vom Namespace.
- **Akkustand.** Für das NiMH-Pack mit 16 Zellen wird der Ladezustand aus der Spannung geschätzt und als `sensor_msgs/BatteryState` auf `battery` sowie in Prozent auf `batteryPercent` veröffentlicht. Die Parameter stehen unter `battery.*`. Die Temperatur fehlt, weil das Board den NTC nicht ausgibt.
- **Sechsrad-Roboter.** `parameter/edu_drive.yaml` beschreibt den LümmelBot mit drei Motorcontrollern (vorn, Mitte, hinten) und Skid-Steer-Kinematik. Mit `TEMP` markierte Werte sind vorläufig. Der Node läuft als `luemmelbot_node` im Namespace `luemmelbot`, `EDU_ROBOT_NAMESPACE` überschreibt das.

## Geplant

Änderungen, an denen wir arbeiten, stehen hier, bevor sie übernommen werden.

- (noch nichts)

## Lizenz

Es gilt die Lizenz des Originals (BSD-3-Clause).
