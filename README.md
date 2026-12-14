# PoC-TA262701013-2

Simulasi kendali torsi lima sendi AVS dengan kompensasi gravitasi, pengereman setelah pulsa, visualisasi RViz, dan grafik respons langsung di PlotJuggler.

## Struktur folder

Folder utama `PoC-TA262701013-2/` berisi README ini. Semua file untuk menjalankan simulasi berada di `avs_live/`.

| Lokasi dari folder utama | Isi |
| --- | --- |
| `avs_live/avs_live.launch.py` | Perintah masuk untuk membuka simulator, panel torsi, dan RViz. |
| `avs_live/simulate_live.py`, `avs_live/panel_torsi.py` | Simulator ROS 2 dan panel input torsi J1–J5. |
| `avs_live/simulasi_avs.py`, `avs_live/animate_avs.py` | Model dinamika dan parameter robot yang dipakai oleh simulator. |
| `avs_live/avs_stik.urdf`, `avs_live/avs_stik.rviz` | Model sendi dan konfigurasi tampilan RViz. |
| `avs_live/meshes/` | Mesh CAD robot dan clamp. Mesh link untuk `visual:=lengkap` ada di `meshes/robot/`. |
| `avs_live/plotjuggler_avs.xml` | Layout grafik torsi, sudut, dan kecepatan. |
| `avs_live/computed_torque.py`, `avs_live/panel_ctc.py` | Pengendali dan panel untuk mode `computed_torque`. |

## Yang dibutuhkan

- Ubuntu 24.04, termasuk melalui WSL 2 dengan dukungan GUI di Windows.
- ROS 2 Jazzy dengan RViz dan `robot_state_publisher`.
- Python 3 dengan NumPy, SciPy, Matplotlib, dan Tkinter.
- PlotJuggler dan plugin ROS 2 untuk menampilkan grafik langsung.

## Menjalankan simulasi

Di terminal Ubuntu, masuk ke folder `PoC-TA262701013-2/` yang berisi `README.md`, lalu jalankan seluruh blok berikut.

```sh
source /opt/ros/jazzy/setup.bash
cd avs_live
ros2 launch ./avs_live.launch.py mode:=dinamika visual:=lengkap plot:=false
```

Mode `dinamika` membuka simulator dan panel torsi terlebih dahulu, kemudian membuka RViz tiga detik berikutnya. `visual:=lengkap` menampilkan model CAD robot.

Masukkan torsi bertanda untuk J1-J5 dan **Durasi step (s)**, lalu tekan **Jalankan step**. Kelima nilai torsi mulai bersamaan dan memakai durasi yang sama. Durasi dibulatkan ke langkah simulasi terdekat (5 ms). Saat waktunya habis, input kembali nol. Torsi total merupakan jumlah input aktif, kompensasi gravitasi, dan torsi rem.

Untuk membandingkan respons tanpa kompensasi, klik **Reset pose**, isi torsi dan durasi, lalu klik **Step tanpa kompensasi**. Simulator mematikan kompensasi tepat saat step dimulai. Setelah step selesai, kompensasi tetap nonaktif sampai diaktifkan kembali atau pose di-reset.

**Rem setelah step** aktif secara bawaan. Tepat setelah input nol, simulator memberi torsi rem `−M(q) dq / 0.25 s` agar kecepatan berkurang. Selama step, torsi rem nol. Konstanta waktu 0,25 s adalah pilihan untuk simulasi. Untuk melihat efeknya, mulai dari **Reset pose**, beri J2 `+0,20 N·m` selama `0,20 s`, lalu ulangi dari pose awal dengan rem dimatikan. Pertahankan kompensasi gravitasi aktif untuk kedua uji.

Simulator menjeda gerak dan membatalkan perintah aktif sebelum melewati batas sudut. Jika kompensasi sedang mati, nyalakan kembali untuk melanjutkan dari pose saat berhenti. Jika kompensasi sudah aktif, **Nolkan input** juga melanjutkan dari pose itu. **Reset pose** memulihkan pose awal dengan kompensasi aktif dan mempertahankan pilihan rem.

Pengirim perintah ROS dapat memberikan lima nilai pada `/avs_sim/torque_cmd` dalam urutan J1-J5 untuk memperbarui input kontinu. Tambahkan durasi dalam detik sebagai nilai keenam untuk menjalankan step yang kembali ke nol. Nilai ketujuh bersifat opsional dan mengatur kompensasi saat step dimulai (`0` untuk nonaktif atau `1` untuk aktif).

## Menjalankan RViz terpisah

Jika `simulate_live.py` dan `panel_torsi.py` sudah berjalan, buka terminal ROS 2 lain dari folder ini dan jalankan:

```sh
ros2 launch ./avs_live.launch.py mode:=visualisasi visual:=stik
```

Mode ini membuka RViz dan memakai posisi sendi dari simulator yang sudah aktif. Gunakan `visual:=lengkap` untuk menampilkan model CAD.

## PlotJuggler

Biarkan simulasi berjalan. Buka terminal Ubuntu kedua dan jalankan:

```sh
source /opt/ros/jazzy/setup.bash
ros2 run plotjuggler plotjuggler
```

1. Di **Streaming**, pilih **ROS2 Topic Subscriber**, klik **Start**, centang topik dengan awalan `/avs_sim/plot/`, lalu tekan **OK**.
2. Setelah **Timeseries List** terisi, buka **Layout → Load Layout** dan pilih `avs_live/plotjuggler_avs.xml` dari folder proyek.
3. Aktifkan streaming sebelum menjalankan pulsa. Tab **Ringkasan** menampilkan torsi, sudut, dan kecepatan. Tab **Torsi per sendi** merinci input, kompensasi, rem, dan torsi total. Tab **Sudut dan batas** menampilkan batas sudut tiap sendi.

Data grafik tetap terbit saat simulasi dijeda oleh batas sudut. Perintah dan torsi aktif bernilai nol selama jeda.

## Konvensi tanda

Arah putar menggunakan aturan tangan kanan terhadap sumbu lokal positif pada model DH AVS. Sudut, kecepatan sudut, dan torsi memakai tanda yang sama untuk setiap sendi. Pada frame DH basis, +Z₀ mengarah ke bawah, sehingga vektor gravitasi fisik adalah `[0, 0, +9.81]` m/s². Torsi kompensasi melawan momen yang ditimbulkan gravitasi. Acuannya adalah *Model Robot AVS*, slide 5–7, dan B200 Tabel 2.6 untuk batas sudut.

| Sendi | Sumbu positif DH | Batas model |
| --- | --- | --- |
| J1 | +Z₀ | −135° … +135° |
| J2 | +Z₁ | −15° … +110° |
| J3 | +Z₂ | −90° … +40° |
| J4 | +Z₃ | −130° … +130° |
| J5 | +Z₄ | −60° … +45° |
