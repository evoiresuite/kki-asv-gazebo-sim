# KKI ASV Gazebo Simulation

Simulasi robot darat pada lintasan **KKI 2026 kategori ASV** menggunakan **ROS 2 Jazzy** dan **Gazebo Harmonic**. Robot bergerak dari titik start, melewati 10 gerbang bola merah-hijau, memotret kotak biru dan kotak hijau, lalu docking di dermaga. Seluruh pergerakan divisualisasikan di **RViz2**.

> Project mata kuliah di Politeknik Negeri Batam, oleh Aprilita Sinaga.

![Gazebo dan RViz](docs/images/overview.png)

## Fitur

- Lapangan 30 × 30 m dibuat otomatis dari satu file konfigurasi (`course.py`)
- Robot differential drive dengan kamera
- Perencanaan jalur spline Catmull-Rom melewati tengah setiap gerbang
- Pengendali Pure Pursuit untuk mengikuti jalur
- Deteksi kotak biru dan hijau dengan OpenCV (HSV), foto disimpan otomatis
- Visualisasi RViz: lapangan, robot, jalur rencana, jejak robot, kamera live, foto terakhir

## Misi

| No | Tahap | Keterangan |
|----|-------|------------|
| 1 | Start | Posisi (25,0; 4,0) m menghadap ke atas |
| 2 | Gerbang | Melewati 10 pasang bola merah (kiri) dan hijau (kanan), berlawanan arah jarum jam |
| 3 | Foto kotak biru | Berhenti di depan kotak, ambil foto, cek warna dan bentuk |
| 4 | Foto kotak hijau | Berhenti di depan kotak, ambil foto, cek warna dan bentuk |
| 5 | Docking | Mendekati dermaga dengan 3 bola biru dengan kecepatan rendah |

## Struktur Repositori

```
.
├── course.py          # Layout lapangan, posisi objek, dan segmen misi
├── generate_world.py  # Membuat world Gazebo (kki_asv_world.sdf) dari course.py
├── kki_asv_world.sdf  # World Gazebo hasil generate
├── planner.py         # Spline Catmull-Rom, Pure Pursuit, konversi pose
├── mission.py         # Node ROS 2: state machine misi, deteksi warna, publikasi RViz
├── test_plan.py       # Uji jalur offline tanpa Gazebo
├── kki.rviz           # Konfigurasi RViz
└── docs/images/       # Screenshot hasil simulasi
```

## Kebutuhan

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- `ros-jazzy-ros-gz`, `ros-jazzy-rviz2`
- Python 3 dengan `numpy` dan `opencv-python` (atau `python3-opencv`)

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 python3-opencv python3-numpy
```

## Cara Menjalankan

Buka 4 terminal, jalankan berurutan.

**Terminal 1: world dan Gazebo**
```bash
git clone https://github.com/evoiresuite/kki-asv-gazebo-sim.git
cd kki-asv-gazebo-sim
python3 generate_world.py
gz sim -r kki_asv_world.sdf
```

**Terminal 2: bridge ROS 2 dan Gazebo**
```bash
source /opt/ros/$ROS_DISTRO/setup.bash
ros2 run ros_gz_bridge parameter_bridge \
  /cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist \
  /odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
  /ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry \
  /camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image
```

**Terminal 3: node misi**
```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd kki-asv-gazebo-sim
python3 mission.py
```

**Terminal 4: RViz**
```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd kki-asv-gazebo-sim
rviz2 -d kki.rviz
```

Foto hasil deteksi tersimpan di `~/kki_photos/`.

## Arsitektur Sistem

```
Gazebo (robot, kamera, world)
   │  /camera/image_raw   /ground_truth   /odom
   ▼
ros_gz_bridge
   ▼
mission.py ──► /cmd_vel ──► ros_gz_bridge ──► Gazebo (roda robot)
   │
   └──► /plan  /trail  /field_markers  /robot_markers  /dashboard/image  TF
                          ▼
                        RViz2
```

| Topic | Arah | Fungsi |
|-------|------|--------|
| `/cmd_vel` | ROS → Gazebo | Perintah kecepatan robot |
| `/odom`, `/ground_truth` | Gazebo → ROS | Odometri dan posisi robot |
| `/camera/image_raw` | Gazebo → ROS | Citra kamera robot |
| `/plan` | mission → RViz | Rencana jalur seluruh misi |
| `/trail` | mission → RViz | Jejak asli robot |
| `/field_markers`, `/robot_markers` | mission → RViz | Objek lapangan dan model robot |
| `/dashboard/image` | mission → RViz | Foto hasil deteksi terakhir |

## Cara Kerja

### 1. Lingkungan simulasi
`generate_world.py` membaca `course.py` lalu menulis `kki_asv_world.sdf`: 10 pasang bola, dua kotak (0,5 m), dinding dermaga dengan 3 bola biru, garis tepi lapangan, dan robot. Lantai berwarna cokelat agar tidak mengganggu deteksi warna hijau dan biru.

### 2. Robot
Differential drive dengan dua roda (radius 8 cm, jarak antar roda 34 cm), dua caster, dan kamera 640 × 480 pada 15 Hz. Kecepatan dibatasi 1,5 m/s (linear) dan 2,0 rad/s (sudut).

### 3. Perencanaan jalur
Titik tengah tiap gerbang dihitung dari posisi bola merah dan hijau. Titik-titik tersebut dihubungkan dengan spline Catmull-Rom (centripetal) sehingga jalur halus dan melewati tengah gerbang. Misi dibagi 3 segmen:

1. Start → 10 gerbang → posisi foto kotak biru
2. Kotak biru → posisi foto kotak hijau
3. Kotak hijau → dermaga

### 4. Pengendalian gerak
Pure Pursuit mengejar titik *lookahead* 1,0 m di depan robot. Jika selisih arah lebih dari 0,8 rad, robot berputar di tempat lebih dulu. Kecepatan maksimum 0,8 m/s, diturunkan menjadi 0,3 m/s saat docking.

### 5. State machine misi

```
NAV ──► ALIGN ──► ACT ──► (segmen berikutnya) ──► DONE
```

- `NAV`: mengikuti jalur
- `ALIGN`: menyesuaikan arah hadap di titik berhenti
- `ACT`: diam 1,5 detik, lalu foto atau docking

### 6. Deteksi objek
Citra diubah ke HSV, dimasking per warna (hijau dan biru), lalu kontur terbesar diperiksa. Objek dianggap kotak jika hasil `approxPolyDP` memiliki 4 sudut. Foto asli dan foto beranotasi disimpan ke `~/kki_photos/`.

### 7. Visualisasi RViz
`mission.py` mem-publish TF `map → base_link`, marker lapangan dan robot, jalur rencana, jejak robot, dan foto terakhir. `kki.rviz` menampilkan semuanya, termasuk kamera live.

## Pengujian Offline

`test_plan.py` mensimulasikan robot secara kinematik (tanpa Gazebo) dan menghitung jarak minimum robot ke semua marker dan kotak.

```bash
python3 test_plan.py
```

## Hasil

| Tahap | Hasil |
|-------|-------|
| 10 gerbang | [Berhasil / keterangan] |
| Foto kotak biru | [Berhasil / keterangan] |
| Foto kotak hijau | [Berhasil / keterangan] |
| Docking | [Berhasil / keterangan] |

![Robot di start](docs/images/start.png)
![Robot melewati gerbang](docs/images/gerbang.png)
![Foto kotak biru](docs/images/foto_biru.png)
![Foto kotak hijau](docs/images/foto_hijau.png)
![Robot docking](docs/images/docking.png)
![RViz jalur dan jejak](docs/images/rviz.png)

## Keterbatasan dan Pengembangan

- Jalur dibuat dari titik tengah gerbang yang sudah ditentukan, belum memakai pencarian jalur otomatis yang menghindari rintangan (misalnya A*).
- Posisi robot memakai data ground-truth Gazebo, belum estimasi dari sensor.
- Posisi foto dan docking diatur manual di `course.py`.
- Robot darat dipakai sebagai pengganti kapal (ASV).

## Penulis

Aprilita Sinaga, Politeknik Negeri Batam
GitHub: [@evoiresuite](https://github.com/evoiresuite)
