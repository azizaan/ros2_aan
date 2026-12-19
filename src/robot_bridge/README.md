# robot_bridge — ABU Robocon 2027

Paket ROS 2 Jazzy untuk simulasi/pengujian BR (`brm_blue` / `brm_red`), misi
otomatis, kamera USB, dan jembatan serial ESP32.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robot_bridge
source install/setup.bash
```

## Simulasi Gazebo + Nav2 + SLAM + kamera

```bash
# BR biru: Gazebo, RViz, jendela kamera, SLAM, Nav2 (misi mati dulu)
ros2 launch robot_bridge mec_blue.launch.py gui:=true nav:=true slam:=true auto:=false
```

Sisi merah: gunakan `mec_red.launch.py`. Argumen penting:

| Argumen | Default | Keterangan |
|---|---|---|
| `drive` | `tr` | `tr` = gamepad untuk TR, `br` = gamepad untuk BR |
| `nav` | `false` | jalankan Nav2 (`navigate_to_pose`, costmap) |
| `slam` | `false` | SLAM Toolbox (`map -> odom`); `false` memakai `map -> odom` statis |
| `auto` | `false` | jalankan node misi `br_mission_mec` |
| `require_start` | `false` | bila `true`, misi menunggu `std_msgs/Bool true` di `/br/start` |
| `gui` | `true` | buka RViz dan viewer `/camera/image_raw` |
| `gz_gui` | `true` | `false` = Gazebo server saja (tanpa jendela 3D Gazebo, lebih cepat) |
| `spawn_tr` | `true` | `false` = hanya spawn BR (TR tidak ikut disimulasikan) |

> Catatan: `auto:=false` hanya menyalakan simulator/Nav2; robot tidak akan
> bergerak sampai ada goal Nav2, misi `auto:=true`, atau gamepad `drive:=br`.
> Agar simulasi paling cepat, pakai `gz_gui:=false spawn_tr:=false`
> (`gui:=true` tetap menampilkan RViz + kamera). Fisika arena memakai step
> 250 Hz sehingga simulasi mendekati real-time (sebelumnya 1 ms/1000 Hz
> hanya ~0.25 RTF).
>
> Tinggi robot (`slide_z`) dihitung dari kontak 4 roda terhadap kontur arena
> (lantai, tangga, ramp, L1, L2), dengan clearance 5 mm. Robot tidak lagi
> terangkat saat melintas di samping tangga (lajur awal x=4.35) atau
> melayang di ramp. Untuk simulasi, `slam:=true` memakai
> `config/slam_br_sim.yaml` (scan matching 2D dimatikan karena odometri
> Gazebo sempurna) agar `map -> odom` tidak drift ketika ketinggian lidar
> berubah di ramp; robot asli tetap memakai `slam_br.yaml`.

## Kamera USB Logitech 1080p (Pi 5)

Driver V4L2/OpenCV tanpa dependensi `usb_cam`:

```bash
ros2 launch robot_bridge camera.launch.py \
  device:=/dev/video0 width:=1920 height:=1080 fps:=30.0 fourcc:=MJPG
```

Topik: `/camera/image_raw` (`sensor_msgs/Image`, `rgb8`, frame
`gripper_camera`) dan `/camera/camera_info` (`CameraInfo`). Parameter dapat
diubah via launch atau `--ros-args -p device:=... -p fourcc:=...`; bila kamera
tidak mendukung MJPG, gunakan `fourcc:=YUYV` atau kosongkan lewat file
parameter YAML.

## Jembatan serial ESP32

```bash
ros2 launch robot_bridge serial_bridge.launch.py \
  port:=/dev/ttyUSB0 baud:=115200 cmd_topic:=/cmd_vel cmd_timeout:=0.5
```

Parameter: `port`, `baud`, `serial_timeout`, `reconnect_period`,
`cmd_timeout`, `cmd_topic`, `joy_topic`, `enable_joy`. Protokol tetap
`CMD,<vx>,<vy>,<omega>\n` dan `ACT,<tombol>\n`; watchdog mengirim
`CMD,0.00,0.00,0.00\n` bila tidak ada `/cmd_vel` selama `cmd_timeout`.
Feedback encoder/IMU/limit switch menunggu kepastian dari tim elektrikal.

## Misi BR (FSM + Behavior Tree)

`br_mission_mec` menjalankan langkah `MISSION` (sisi biru dicerminkan otomatis)
dengan FSM `IDLE -> RUNNING -> PAUSED/RECOVERY -> DONE/ABORTED` dan BT
`Sequence`/`Retry`/`Fallback` (`robot_bridge/mission_bt.py`).

Topik kontrol:

- `/br/freeze` (`std_msgs/Bool`): `true` = Freeze (pause semua aktuator),
  `false` = Resume.
- `/br/start` (`std_msgs/Bool`): start switch; dipakai bila `require_start=true`
  (di simulasi default langsung mulai).
- `/mission/state` (`std_msgs/String`): state FSM terkini.

Batas waktu pertandingan default 180 detik (`match_time_limit`); saat habis
robot berhenti dan state menjadi `DONE`. Di simulasi, node `br_sim_driver`
juga mendengarkan `/br/freeze` dan langsung menghentikan kecepatan slide/roda.

## Skor Rulebook V1.1

`robot_bridge/rulebook.py` berisi `RulebookScorer` (murni Python, teruji):
transfer 5 poin sekali per blok, poin Earth/Sky L1/L2, kepemilikan Earth
terkunci, flip warna Sky, Complete Tower, Sanctuary Mandate (latch), Mustika
250 poin, pengecualian objek yang masih dipegang saat buzzer, dan tie-breaker.

## Tes

```bash
PYTHONPATH="src/robot_bridge:$PYTHONPATH" python3 -m pytest -q \
  src/robot_bridge/test/test_terrain.py \
  src/robot_bridge/test/test_mission_fsm.py \
  src/robot_bridge/test/test_mission_bt.py \
  src/robot_bridge/test/test_rulebook.py
```

## Batasan saat ini

- Driver motor/encoder/IMU/limit switch dan feedback serial belum tersedia
  (menunggu tim elektrikal); `br_sim_driver` hanya untuk simulasi.
- Misi default adalah urutan video 14 langkah; logika strategi penuh
  (tower/mustika) dapat memakai `RulebookScorer` dan BT yang sama.
- `arm_teleop.py`, `br_pad.py`, `fantech_wgps.yaml`, `br_description` dibiarkan
  apa adanya agar kompatibel dengan tim TR; `arena_world.sdf` hanya diubah step
  fisikanya (1 ms -> 4 ms / 250 Hz) untuk memperbaiki RTF simulasi.
