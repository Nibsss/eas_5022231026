# eas_5022231026 — Robot Patroli Otonom TurtleBot3

EAS **Sistem Robot Otonom (EE234755)**, Gasal 2026/2027, Departemen Teknik Elektro ITS
Ahmad Nibras Qolby — NRP 5022231026

TurtleBot3 Burger pada simulasi Gazebo `turtlebot3_house` (ROS 1 Noetic). Robot membangun peta dengan gmapping, melokalisasi diri dengan AMCL, lalu mengunjungi titik-titik patroli di beberapa ruangan secara otonom melalui `move_base` dan kembali ke titik awal tanpa teleop.

- Video demo: https://youtu.be/C8InW3tPJfg
- Rosbag (`mapping.bag`, `mission.bag`): https://drive.google.com/drive/folders/1ZhKoIx1nFnKbheWadkc3EgwpUiUYJoOg

## Struktur package
```
eas_5022231026/
├── CMakeLists.txt, package.xml
├── config/
│   ├── patrol_points.yaml     # titik patroli (frame map) — ganti di sini tanpa mengubah kode
│   ├── mission.yaml           # parameter mission_manager
│   └── gmapping.yaml          # parameter SLAM (Soal 3)
├── launch/
│   ├── eas_patrol.launch      # map_server + AMCL + move_base + node misi (+ RViz)
│   ├── mapping.launch         # gmapping + rosbag mapping.bag
│   └── record_mission.launch  # rosbag mission.bag
├── maps/                      # map.pgm, map.yaml (hasil Soal 3)
├── msg/                       # ObstacleStatus.msg, MissionStatus.msg
├── srv/                       # StartPatrol.srv
├── rviz/eas_patrol.rviz
├── results/                   # keluaran pose_analysis.py (Soal 5)
└── scripts/
    ├── mission_manager.py     # urutan titik patroli, goal ke move_base via actionlib
    ├── safety_monitor.py      # /scan -> /obstacle_status
    ├── patrol_logger.py       # /patrol_path, /odom_path, ringkasan metrik CSV
    └── pose_analysis.py       # quaternion->yaw, plot /odom vs /amcl_pose
```

## Instalasi
Ubuntu 20.04 + ROS Noetic (native atau WSL2).
```bash
sudo apt install ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-gmapping ros-noetic-slam-gmapping ros-noetic-amcl ros-noetic-move-base \
  ros-noetic-map-server ros-noetic-dwa-local-planner
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/Nibsss/eas_5022231026.git
chmod +x eas_5022231026/scripts/*.py
cd ~/catkin_ws && catkin_make && source devel/setup.bash
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
echo "export DISABLE_ROS1_EOL_WARNINGS=1" >> ~/.bashrc   # mencegah dialog EOL yang mengunci RViz
```

## 1. Pemetaan (Soal 3)
```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch             # terminal 1
roslaunch eas_5022231026 mapping.launch                        # terminal 2 (rekam bags/mapping.bag)
rosrun turtlebot3_teleop turtlebot3_teleop_key                 # terminal 3
rosrun map_server map_saver -f $(rospack find eas_5022231026)/maps/map   # simpan sebelum Ctrl+C
```

## 2. Misi patroli (Soal 4)
```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch             # terminal 1
roslaunch eas_5022231026 eas_patrol.launch auto_start:=false \
    initial_pose_x:=1.21 initial_pose_y:=1.61 initial_pose_a:=-1.82   # terminal 2
roslaunch eas_5022231026 record_mission.launch                  # terminal 3 (rekam bags/mission.bag)
rosservice call /start_patrol "{points: [], names: [], return_home: true}"   # terminal 4
```
- `initial_pose_*` = pose robot saat ini pada frame map (cek: `rostopic echo -n1 /odom/pose/pose`). Setelah Gazebo di-restart robot kembali ke spawn: gunakan `initial_pose_x:=-3.0 initial_pose_y:=1.0 initial_pose_a:=0.0`.
- Dengan `auto_start:=true` (default) patroli langsung dimulai begitu `move_base` siap.
- Titik patroli dapat diganti dengan mengedit `config/patrol_points.yaml`, memberi berkas lain lewat `patrol_file:=/path/file.yaml`, atau saat runtime:
  ```bash
  rosservice call /start_patrol "{points: [{x: 1.0, y: 4.0, theta: 1.57}, {x: 5.0, y: 3.0, theta: 0.0}], names: [A, B], return_home: true}"
  rosservice call /stop_patrol
  ```
- `open_rviz:=false` untuk menjalankan tanpa RViz; `move_forward_only:=true` untuk melarang DWA bergerak mundur.

## 3. Analisis pose (Soal 5)
```bash
rosrun eas_5022231026 pose_analysis.py --bag bags/mission.bag --map maps/map.yaml --out results/
```
Menghasilkan `results/yaw_comparison.csv`, `odom_vs_amcl.csv`, `stats.yaml`, `trajectory_odom_vs_amcl.png`, dan `position_difference.png`.

## Node dan antarmuka
| Node | Subscribe | Publish | Service / Action |
|---|---|---|---|
| mission_manager | /amcl_pose, /obstacle_status | /mission_status, /patrol_markers | server /start_patrol, /stop_patrol; client action move_base |
| safety_monitor | /scan | /obstacle_status | – |
| patrol_logger | /amcl_pose, /odom, /obstacle_status, /mission_status | /patrol_path, /odom_path | – |

Custom message: `ObstacleStatus` (jarak & sudut rintangan terdekat, jarak sektor depan, level SAFE/WARNING/DANGER), `MissionStatus` (state, titik aktif, hasil tiap titik). Custom service: `StartPatrol` (daftar `Pose2D`, nama titik, `return_home`).

## Hasil
- Peta: 384×384 px, 0,05 m/px, ±94,5 m² area bebas, 5 ruang.
- Misi: 4/4 titik tercapai (R2, R3, R5, R1) + kembali ke titik awal, 199,7 s, ±38,9 m, tanpa recovery; jarak rintangan minimum 0,278 m.
- Selisih `/amcl_pose` – `/odom`: rata-rata 0,20 m, yaw 0,013 rad.

## Penggunaan AI
Pengerjaan dibantu Claude (Anthropic) untuk perancangan, penulisan kode, troubleshooting, dan draf laporan; seluruh eksperimen dijalankan dan diverifikasi sendiri pada simulasi Gazebo.
