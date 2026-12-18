# br_description — Builder Robot ABU Robocon 2027

Paket ROS berisi URDF robot BR (mecanum, rangka hollow 25×12 mm, 2 pasang kaki pengangkat, gripper belakang) dan URDF lapangan ABU Robocon 2027 sesuai Appendix V1.1. Satuan meter dan kilogram, sumbu mengikuti REP-103 (x maju, y kiri, z atas).

## Isi

| File | Isi |
|---|---|
| `urdf/br_robot.urdf` | Robot BR: 34 link, 33 joint, massa total ≈ 22,7 kg |
| `urdf/abu2027_field.urdf` | Lapangan statis + link `initial_game_objects` (Earth Block, Sky Block, Mustika di posisi awal) |
| `meshes/ramp_wedge.stl` | Bentuk ramp (dipakai URDF lapangan) |
| `launch/display.launch.py` | RViz 2: robot + lapangan + slider sendi |
| `rviz/display.rviz` | Konfigurasi RViz |
| `tools/gen.py` | Generator URDF. Ubah ukuran di sini lalu jalankan `python3 tools/gen.py .` |

## Menjalankan (ROS 2 Humble / Jazzy)

```bash
cd ~/ros2_ws/src
unzip br_description.zip
cd ~/ros2_ws
colcon build --packages-select br_description
source install/setup.bash
ros2 launch br_description display.launch.py
```

Argumen: `field:=false` (tanpa lapangan), `gui:=false` (tanpa slider), `x:= y:= yaw:=` (posisi robot di lapangan; bawaan = Start Zone dalam tim merah, menghadap +y).

## ROS 1 (Noetic)

URDF-nya bisa dipakai langsung. Salin paket ke `catkin_ws/src`, ganti `package.xml`/`CMakeLists.txt` dengan versi catkin, lalu:

```bash
roslaunch urdf_tutorial display.launch model:=$(rospack find br_description)/urdf/br_robot.urdf
```

## Frame lapangan

Frame `field`: titik nol di tengah lapangan di lantai Ground. +x ke sisi biru, +y ke sisi Storage dan Mustika Pillar (atas pada gambar Appendix). Contoh posisi (m):

| Tempat | x | y | z lantai |
|---|---|---|---|
| Start Zone dalam merah (BR) | −4,35 | −5,15 | 0 |
| Kaki ramp merah | −3,5 | 2,7 | 0 |
| Transfer Area merah (tengah) | −3,5 | −1,3 | 0,6 |
| Titik naik L2 (sisi barat) | −1,78 | 0 | 0,6 |
| Building Spot L2 barat daya | −1,25 | −1,25 | 0,9 |
| Central Pillar | 0 | 0 | 0,9 (puncak 1,7) |

## Joint yang bisa digerakkan

| Joint | Jenis | Batas | Fungsi |
|---|---|---|---|
| `front_deploy` | prismatic | 0 … 0.12 m | Geser modul kaki depan maju (deploy sekali saat start) |
| `front_legs_joint` | prismatic | -0.02 … 0.33 m | Kaki depan naik-turun (posisi telapak terhadap bidang roda; + = terangkat) |
| `rear_leg_right_joint` | prismatic | -0.32 … 0.04 m | Kaki belakang kanan |
| `rear_leg_left_joint` | prismatic | -0.32 … 0.04 m | Kaki belakang kiri (motor sendiri, disinkronkan software) |
| `gripper_lift` | prismatic | 0 … 0.35 m | Lift gripper |
| `gripper_side_shift` | prismatic | -0.09 … 0.09 m | Geser samping kepala gripper |
| `gripper_head_deploy` | prismatic | -0.23 … 0 m | Kepala gripper mundur (deploy sekali saat start, −0,23 = terpasang) |
| `main_clamp_left_joint` | prismatic | 0.1 … 0.229 m | Penjepit utama: jarak pelat dari tengah (0,172 = menjepit Earth Block) |
| `main_clamp_right_joint` | prismatic | 0.1 … 0.229 m | Mimic dari main_clamp_left_joint |
| `top_clamp_lift` | prismatic | 0 … 0.24 m | Penjepit atas naik-turun |
| `top_clamp_left_joint` | prismatic | 0.095 … 0.15 m | Penjepit atas: jarak piringan dari tengah (0,10 = menjepit Sky Block/Mustika) |
| `top_clamp_right_joint` | prismatic | 0.095 … 0.15 m | Mimic dari top_clamp_left_joint |
| `top_clamp_flip` | revolute | -3.1416 … 3.1416 rad | Putar Sky Block (flip = π) |

Joint continuous (roda): `wheel_front_right_joint`, `wheel_front_left_joint`, `wheel_rear_right_joint`, `wheel_rear_left_joint`, `front_foot_wheel_right_joint`, `front_foot_wheel_left_joint`, `rear_foot_wheel_right_joint`, `rear_foot_wheel_left_joint`.

Posisi awal saat start (muat 700 × 700 × 700 mm): `front_deploy` 0, `front_legs_joint` 0,24, kaki belakang 0,015, `gripper_lift` 0, `gripper_head_deploy` 0, `main_clamp_left_joint` 0,20, `top_clamp_lift` 0.
Posisi siaga saat main: `front_deploy` 0,12, `front_legs_joint` 0,33, kaki belakang 0,04, `gripper_head_deploy` −0,23, `top_clamp_lift` 0,24.

Urutan naik ke L2 dalam nilai joint (badan diangkat dengan menggerakkan `base_footprint` → `base_link` di simulasi, atau dari odometri di robot asli):

1. Dekati dinding sampai bumper 10 mm, `front_legs_joint` 0,33.
2. `front_legs_joint` 0,30, kaki belakang 0 (menapak).
3. Badan naik 0,32 m: `front_legs_joint` −0,02, kaki belakang −0,32.
4. Maju 0,52 m dengan roda kaki belakang.
5. Badan turun 0,02 m: `front_legs_joint` 0, kaki belakang −0,30.
6. Kaki kembali: `front_legs_joint` 0,33, kaki belakang 0,04.

## Frame sensor dan alat

`imu_link`, `tof_front_left`, `tof_front_right`, `tof_front_down`, `tof_rear_down`, `tof_side_left`, `tof_gripper_back`, `gripper_camera`, `sky_color_sensor`, serta frame kerja `main_clamp_tcp` (tengah Earth Block bawah saat dijepit) dan `top_clamp_tcp` (tengah Sky Block/Mustika).
Posisi sensor adalah usulan desain, jadi sesuaikan dengan pemasangan asli.

## Catatan

- Geometri memakai bentuk dasar (box/cylinder), bukan mesh CAD, supaya ringan dan mudah diubah lewat `tools/gen.py`. Collision = visual.
- Roller mecanum tidak dimodelkan. Untuk Gazebo, pakai plugin planar move / gerak holonomik di `base_footprint`, bukan gesekan roller.
- Massa dan inersia adalah perkiraan (kotak pembatas tiap link), bukan hasil timbang.
- Belum ada tag `ros2_control`. Tambahkan sesuai driver motor tim.
