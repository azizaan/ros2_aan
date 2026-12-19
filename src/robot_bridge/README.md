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
| `wait_for_tr` | `true` | `true` = BR menunggu penyerahan Earth/Sky/Mustika dari TR manual lewat service; otomatis `false` bila `spawn_tr:=false` |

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

## Misi ala video referensi (TR manual + BR otomatis)

Video referensi `ssstik.io_1797653963677.mp4` adalah demo ROS 2 Jazzy +
Gazebo + aplikasi Flutter: TR merah manual dari iPhone, BR otomatis
membangun dua menara lalu membawa Mustika ke L2. Yang diadaptasi ke paket
ini adalah alur BR otomatisnya:

1. `Ramp North -> Ramp Arc -> Ramp Climb -> Ramp Cross -> Ramp Face` dengan
   kecepatan lajur 1.2 m/s dan ramp 0.75 m/s (sebelumnya 0.5/0.4).
2. `Membuka capit` lalu mengambil **2 Earth Block bertumpuk** di Transfer
   Area (`main_clamp = 0.172`, `gripper_lift` mengangkat beban), strafing
   mecanum ke Building Spot L1 shared `(0, -2.60)` lalu `Seat Earth`.
3. Kembali ke Transfer Area, mengambil Sky Block dengan `top_clamp = 0.101`
   pada `top_clamp_lift = 0.24`, lalu `Place/Withdraw/Fold Sky` di puncak
   menara pertama.
4. Mengulang Earth + Sky untuk menara kedua di Building Spot L1 sudut
   `(-2.72, -2.72)`; memakai `gripper_side_shift = -0.08` agar capit tepat
   di titik menara tanpa badan menabrak barrier.
5. Menerima Mustika dari simulasi penyerahan TR, menjepitnya dengan
   `top_clamp = 0.108`, melipat wadah, lalu naik ke L2 memakai kaki depan/
   belakang + `body_lift` (urutan sama seperti README `br_description`).
6. Mecanum dipakai untuk strafing samping/diagonal dan putar di tempat;
   verifikasi mekanum Nav2 juga diperbaiki (`min_y_velocity_threshold`
   0.5 -> 0.001, batas kecepatan 1.2 m/s, rotasi 2.5 rad/s dialirkan ke
   `velocity_smoother` dan MPPI).
7. Setelah Sanctuary Mandate terpenuhi (2 Complete Tower, 1 shared),
   Mustika di-enshrine di Central Pillar. `RulebookScorer` melaporkan skor
   simulasi (contoh hasil uji: 420 poin, `sanctuary=True`,
   `mustika_enshrined=True`) ke topik `/mission/score`.

Keterangan simulasi blok: launch `mec_blue/red` membridge service Gazebo
`/world/arena_world/set_pose`. Di `arena_world.sdf`, 53 objek skor (Earth,
Sky, Mustika) dijadikan static + tanpa collision agar tidak bisa menembus
lapangan/terlempar saat dipindahkan secara kinematik lewat service; robot
tetap menggerakkan capit/joint secara nyata dan blok mengikuti TCP capit
(termasuk rotasi `top_clamp_flip`). Semua request `set_pose` async
di-flush sebelum attach/release agar tidak ada teleport basi yang membuat
blok menempel/loncat. Di robot asli bagian ini digantikan manipulator fisik.

Aturan warna Sky Block (Rulebook 3.5.6 & Figure 4): blok Sky memiliki sisi
merah dan biru. Sisi merah memakai `sky_1/sky_10` lalu diputar
`top_clamp_flip = +90°` (merah di atas); sisi biru memakai `sky_3/sky_12`
lalu dicerminkan `top_clamp_flip = -90°` (biru di atas). Blok yang sudah
di atas menara tidak bisa lagi berubah warna hanya karena teleport; pose
akhir diverifikasi biru di atas untuk tim biru.

Topik tambahan: `/mission/status` (status langkah, mirip overlay video) dan
`/mission/score`. Misi auto mengirim velocity langsung lewat `/br/cmd_vel`
(terpisah dari rantai Nav2 `velocity_smoother/collision_monitor`) supaya
tidak terjadi rebutan `/cmd_vel` saat `nav:=true`.

## TR manual (Fantech) + penyerahan otomatis ke BR

Model TR (`models/robots/tr_blue.sdf`, `tr_red.sdf`) mengikuti mekanisme TR
pada video referensi: sasis mecanum + lift 0..0.75 m, **frame depan turquoise**
(dua kolom rahang yang mengapit **2 Earth bertumpuk** atau **1 Mustika**), rel
atas putih dengan **slider biru**, dan **baki/laci Sky abu-abu** di belakang.
TR juga punya **kamera POV sendiri** (`/tr/camera/image_raw`) yang terpasang di
carriage sehingga frame terlihat seperti layar remote TR di video; saat
`gui:=true`, jendela `TR camera / POV` menampilkan gambar + overlay status dan
koordinat. TR dapat membawa maksimal **3 blok** (2 Earth + 1 Sky), sedangkan
Mustika tidak boleh dibawa bersama blok apa pun dan baru boleh diambil setelah
Sanctuary Mandate terpenuhi.

Batas operasi TR juga ditegakkan di controller mengikuti Rulebook 3.2/4.3:
badan tidak bisa keluar lapangan 11×11 m, tidak bisa masuk L1/L2 selain
Transfer Area, dan hanya bisa naik ke Transfer Area lewat **ramp atau tangga**
(tidak bisa memanjat dinding/bibir tinggi dari samping).

Jalankan pertandingan penuh sisi biru (gamepad mengontrol TR, BR otomatis
menunggu penyerahan):

```bash
# dengan jendela Gazebo + RViz + kamera
ros2 launch robot_bridge mec_blue.launch.py auto:=true drive:=tr gui:=true gz_gui:=true

# headless / paling cepat untuk validasi
ros2 launch robot_bridge mec_blue.launch.py auto:=true drive:=tr gui:=false gz_gui:=false
```

Sisi merah memakai `mec_red.launch.py`. Untuk simulasi BR saja (perilaku lama
yang men-stage blok sendiri): `auto:=true spawn_tr:=false`. Simulasi TR saja:
`ros2 launch robot_bridge sim_blue.launch.py` (atau `sim_red.launch.py`). Pada
simulasi TR saja tanpa BR, pengambilan Mustika tetap menunggu
`/br/sanctuary_ready=true`; untuk uji mekanisme saja bisa tambahkan
`require_sanctuary:=false`.

Kontrol Fantech TR (`tr_controller`, membaca topic `/joy` langsung sesuai
`config/fantech_wgps.yaml`):

| Input | Fungsi |
|---|---|
| axis 1 / 0 / 2 | maju-mundur / geser kiri-kanan / putar (mecanum, mati otomatis 0.5 s bila tidak ada input) |
| tombol 4 (Y) / 0 (A) | lift naik / turun |
| tombol 1 (B) | rahang: ambil 2 Earth bertumpuk atau Mustika (di dekat Storage Area/pilar), atau serahkan Earth/Mustika di Transfer Area |
| tombol 3 (X) | baki Sky: ambil Sky warna tim di Ground Shared Area, atau serahkan Sky di Transfer Area |
| tombol 6 | laci Sky maju/masuk manual |
| tombol 7 / 9 (RB/RT) | speed up / down (0.2x..2.0x; default 1.5 m/s) |

Urutan kerja sama: TR mengambil blok Earth dari Storage Area sisi tim dan Sky
dari Ground Shared Area (Sky diputar `top_clamp_flip`: biru `-90°` agar biru di
atas, merah `+90°` agar merah di atas). Di Transfer Area, tombol B/X menaruh blok
di titik serah `(±3.5, -1.59)`; BR menunggu **di luar kotak Transfer Area**
(`x=±2.60`) supaya area penaruhan kotak tidak terhalang, lalu setelah blok siap
BR memanggil service `std_srvs/Trigger` `/tr/take_earth`, `/tr/take_sky`,
`/tr/take_mustika` (pesan JSON `{"kind": ..., "ids": [...]}`), masuk ke Transfer
Area, menempelkan blok ke capit, dan melanjutkan misinya. Di simulasi, blok tetap
static + tanpa collision dan dipindahkan lewat service Gazebo `set_pose` (robot
TR kinematic tanpa collision; tinggi badan mengikuti ramp/tangga lewat sampel
tapak). BR mempublikasikan `/br/sanctuary_ready` (`std_msgs/Bool`,
transient-local) setelah dua menara + Sky memenuhi Sanctuary Mandate; TR menolak
Mustika (`TUNGGU SANCTUARY MANDATE`) sampai sinyal ini `true`. Status TR dapat
dipantau di `/tr/status`, odometri di `/tr/odom`, dan POV di
`/tr/camera/image_raw` (bisa juga dibuka manual dengan
`ros2 run robot_bridge cam_view --ros-args -p topic:=/tr/camera/image_raw -p title:="TR camera / POV" -p hud:=true`).

Yang belum diport dari video: aplikasi Flutter/remote iPhone penuh dan deteksi
kamera AI (Earth/Sky/Mustika) karena kode/model AI dan UI Flutter tidak ada di
repo ini; POV TR, mekanisme lift/frame/baki, status, dan kontrol Fantech sudah
diimplementasikan langsung di ROS 2/Gazebo. Misi default tetap versi video ini
dengan parameter `match_time_limit` 180 detik; validasi headless TR manual
sintetis + BR otomatis biru (default speed 1.5) selesai dalam 175.0 s sim,
420 poin, `sanctuary=True`, `mustika_enshrined=True`, tanpa timeout. Uji batas
area juga memverifikasi TR tidak keluar lapangan, tidak bisa menembus dinding
L1/dari samping strip tinggi, tetapi tetap bisa naik/turun lewat ramp dan
tangga. Posisi tunggu BR di luar Transfer Area terverifikasi di `x=±2.62`
(badan BR tidak masuk kotak Transfer Area sampai blok siap diambil).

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
- Misi default adalah urutan penuh ala video referensi (2 menara + Mustika
  ke L2/Central Pillar). Blok disimulasikan lewat service Gazebo `set_pose`;
  genggaman fisik dengan friksi gripper belum divalidasi untuk robot asli.
- Aplikasi Flutter/phone remote TR dan pipeline AI kamera (klasifikasi blok/
  Mustika) belum diimplementasikan; misi BR saat ini deterministik.
- Genggaman fisik blok dengan friksi capit (di luar simulasi `set_pose`) dan
  feedback serial/encoder/limit switch masih menunggu hardware/teknisi.
- `arm_teleop.py` (legacy) dan `br_pad.py` tetap tersedia untuk kontrol BR manual
  (`drive:=br`); TR sekarang memakai `tr_controller`. `fantech_wgps.yaml` dan
  `br_description` dipertahankan agar kompatibel dengan tim.
- `arena_world.sdf` memakai step fisika 250 Hz; posisi awal Mustika diperbaiki
  ke z=0.505 m (atas pilar 0.4 m + radius bola 0.105 m).
