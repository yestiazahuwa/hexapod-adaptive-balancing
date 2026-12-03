# Hexapod Adaptive Body Balancing System (ROS)

Sistem kendali keseimbangan (*body leveling & adaptive balancing*) secara *real-time* untuk robot hexapod 18-DOF berbasis ROS (Robot Operating System) pada NVIDIA Jetson Nano. Sistem ini mengintegrasikan pembacaan orientasi IMU dan sensor tekanan telapak kaki ke dalam perhitungan *Inverse Kinematics* (IK) untuk menjaga postur bodi tetap datar saat melewati medan tidak rata maupun bidang miring.

---

## 1. Spesifikasi Perangkat Keras & Sistem
* **Komputer Utama:** NVIDIA Jetson Nano (Ubuntu 18.04, ROS Melodic)
* **Aktuator:** 18x Dynamixel MX-28T (3-DOF per kaki: Coxa, Femur, Tibia) via antarmuka U2D2
* **Sensor Orientasi:** BNO055 9-DOF IMU (pembacaan sudut *Roll* dan *Pitch*)
* **Sensor Gaya Telapak:** 6x RFP602 Force Sensitive Resistors (FSR) melalui dual modul ADC 16-bit I2C ADS1115 (`0x48` & `0x49`)
* **Spesifikasi Fisik Robot:** Bobot total ±3,11 kg

---

## 2. Arsitektur & Alur Kerja Program (`expo_ws`)

Alur pemrosesan data *balancing* berjalan dalam siklus tertutup (*closed-loop*) yang terbagi ke dalam beberapa node dan modul utama:

```text
[Sensor IMU BNO055] ──┐
                      ├──► [sensor.cpp] ──► ROS Topics ──► [subbb.cpp (PID & Profil Medan)]
[6x FSR + ADS1115] ───┘                                             │
                                                                    ▼ (Koreksi dz per kaki)
[Dynamixel Servos] ◄── [servopubb / U2D2] ◄── [inverse.cpp (3-DOF Inverse Kinematics)]
```

1. **Akuisisi Data Sensor (`sensor.cpp` & `ads1115_foot.h`):**
   * Membaca data orientasi aktual bodi (*Roll* dan *Pitch* dalam derajat) dari IMU BNO055 serta nilai tegangan/gaya dari keenam sensor telapak kaki RFP602 melalui ADS1115.
   * Melakukan kalibrasi *offset* awal (`cal_foot.cpp`) dan memublikasikan data ke topik ROS.
2. **Komputasi Kontroler & Profil Balancing (`subbb.cpp`):**
   * Menghitung *error* antara sudut aktual (*Roll*, *Pitch*) terhadap setpoint datar (0°).
   * Menerapkan *Low-Pass Filter* pada pembacaan sudut dan menjalankan algoritma PID dengan pembatasan integral (*anti-windup*) serta saturasi keluaran (`max_dz`) sesuai profil medan aktif (`STAND`, `FLAT`, `SLOPE`, `ROCK`).
   * Menghasilkan nilai kompensasi ketinggian sumbu-Z (Δz) untuk masing-masing dari 6 kaki (kaki pada sisi yang turun akan memanjang +Δz, dan sisi yang naik akan memendek −Δz).
3. **Integrasi ke Inverse Kinematics (`inverse.cpp` & `inverse_header.h`):**
   * Nilai kompensasi Δz langsung dijumlahkan ke koordinat target ujung kaki `(x, y, z + Δz)` sebelum dieksekusi oleh *solver* *Inverse Kinematics* 3-DOF.
   * Menghasilkan sudut target servo untuk masing-masing sendi dan mengirimkannya ke aktuator Dynamixel.

---

## 3. Strategi & Tahapan Tuning Kontroler

Proses *tuning* dilakukan secara bertahap untuk mendapatkan keseimbangan antara respons koreksi kemiringan dan stabilitas bodi agar tidak berosilasi:

* **Penentuan Batas Saturasi (`max_dz`) dan Gain Profil:**
  * Setiap skenario lintasan menggunakan profil parameter tersendiri (`BalProfile`), seperti `BAL_P_STAND` (uji statis papan miring), `SLOPE` (lintasan menanjak/miring), dan `ROCK` (lintasan berbatu).
  * Nilai `max_dz` disesuaikan dengan batas jangkauan mekanis kaki agar koreksi kemiringan hingga 13°–14° tidak terpotong (*saturasi*) sebelum bodi kembali datar.
* **Tuning Proporsional (Kp) & Integral (Ki):**
  * `Kp` dinaikkan secara bertahap hingga bodi robot merespons perubahan kemiringan papan dengan cepat tanpa *overshoot* berlebih.
  * `Ki` (dengan batas *clamping* `Ir` dan `Ip`) digunakan untuk menghilangkan *steady-state error* (sisa kemiringan bodi) mendekati 0°–2° tanpa memicu *integral windup*.
* **Penyesuaian Filter Sudut & Derivatif (Kd):**
  * Frekuensi potong (*cutoff frequency*) filter sudut disesuaikan agar mampu meredam *noise* getaran servo namun tetap responsif terhadap frekuensi langkah kaki (*gait* ±4 Hz) sehingga osilasi *roll* saat berjalan dapat diredam.

---

## 4. Struktur Direktori Workspace

```text
src/expo/
├── include/
│   ├── inverse.cpp           # Implementasi solver 3-DOF Inverse Kinematics
│   └── inverse_header.h      # Definisi struktur kinematika & parameter link kaki
├── src/
│   ├── subbb.cpp             # Node utama kontrol gerak, gait, & algoritma PID balancing
│   ├── sensor.cpp            # Node pembacaan IMU BNO055 & sensor jarak/lingkungan
│   ├── ads1115_foot.h        # Driver I2C ADS1115 untuk 6 sensor telapak kaki RFP602
│   ├── cal_foot.cpp          # Program kalibrasi baseline sensor tekanan telapak kaki
│   ├── servopubb.cpp         # Publisher perintah sudut ke aktuator Dynamixel
│   └── stopp.cpp             # Prosedur penghentian aman (emergency stop)
└── launch/
    └── expo.launch           # Launch file utama sistem robot
```

---

## 5. Cara Menjalankan & Protokol Pengambilan Data Uji

### A. Menjalankan Sistem
```bash
# 1. Clone ke dalam workspace catkin
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone <URL_REPO_KAMU>
cd ~/catkin_ws && catkin_make
source devel/setup.bash

# 2. Kalibrasi sensor kaki (opsional jika posisi sensor berubah)
rosrun expo cal_foot

# 3. Jalankan node utama
roslaunch expo expo.launch
```

### B. Protokol Pengambilan Data (BAL OFF vs BAL ON)
1. **Validasi Statis Papan Miring (`STAND`):**
   * Tempatkan robot di atas papan datar (0°), aktifkan mode `BAL ON`, lalu miringkan papan secara bertahap hingga sudut terukur di *inclinometer* mencapai 12°–14°.
   * Verifikasi nilai koreksi `dz` pada kaki kiri/kanan di terminal dan pastikan sudut *roll*/*pitch* IMU kembali mendekati 0°–2°.
2. **Pengujian Lintasan Dinamis (Jalan Datar, Pecah, Miring, Kelereng):**
   * Lakukan pengambilan data secara berpasangan antara mode **`BAL OFF`** (`mode = 0`) dan **`BAL ON`** (`mode = 1`) pada kondisi baterai dan lintasan yang sama.
   * Simpan log otomatis (`bal_trace_*.csv` dan `bal_log_*.csv` dari direktori `/tmp`) beserta rekaman video untuk setiap sesi pengujian guna menghitung nilai **RMS**, **rata-rata**, dan **deviasi maksimum** *Roll* serta *Pitch*.

---

## 6. Dokumentasi & Hasil Pengujian

> *Bagian ini akan diperbarui setelah proses final tuning dan pengambilan data validasi terbaik selesai dilakukan.*

### A. Ringkasan Perbandingan Performa (BAL OFF vs BAL ON)
| Jenis Lintasan | Metrik | BAL OFF (Mean ± SD) | BAL ON (Mean ± SD) | Penurunan Error (%) |
| :--- | :--- | :---: | :---: | :---: |
| **Papan Miring Statis** | Roll / Pitch (°) | `-` | `-` | `-` |
| **Jalan Datar** | Roll RMS (°) / Pitch RMS (°) | `-` | `-` | `-` |
| **Jalan Pecah** | Roll RMS (°) / Pitch RMS (°) | `-` | `-` | `-` |
| **Jalan Miring** | Roll RMS (°) / Pitch RMS (°) | `-` | `-` | `-` |
| **Lintasan Kelereng** | Roll RMS (°) / Pitch RMS (°) | `-` | `-` | `-` |

### B. Grafik & Video Dokumentasi
* **Grafik Respons Sudut (Roll, Pitch, dan Koreksi `dz`):** *(Belum diunggah)*
* **Video Demonstrasi Pengujian:** *(Belum diunggah)*
