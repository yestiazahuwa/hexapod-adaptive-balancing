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

1. Akuisisi Data Sensor (sensor.cpp & ads1115_foot.h):
   -Membaca data orientasi aktual bodi (Roll dan Pitch dalam derajat) dari IMU BNO055 serta nilai tegangan/gaya dari keenam sensor telapak kaki RFP602 melalui ADS1115.
   -Melakukan kalibrasi offset awal (cal_foot.cpp) dan memublikasikan data ke topik ROS.
2. Komputasi Kontroler & Profil Balancing (subbb.cpp):
   -Menghitung error antara sudut aktual (Roll, Pitch) terhadap setpoint datar ($0^\circ$).
   -Menerapkan Low-Pass Filter pada pembacaan sudut dan menjalankan algoritma PID dengan pembatasan integral (anti-windup) serta saturasi keluaran (max_dz) sesuai profil medan aktif (STAND, FLAT, SLOPE, ROCK).
   -Menghasilkan nilai kompensasi ketinggian sumbu-$Z$ ($\Delta z$) untuk masing-masing dari 6 kaki (kaki pada sisi yang turun akan memanjang $+\Delta z$, dan sisi yang naik akan memendek $-\Delta z$).
3. Integrasi ke Inverse Kinematics (inverse.cpp & inverse_header.h):
   -Nilai kompensasi $\Delta z$ langsung dijumlahkan ke koordinat target ujung kaki $(x, y, z + \Delta z)$ sebelum dieksekusi oleh solver Inverse Kinematics 3-DOF.Menghasilkan sudut target servo untuk masing-masing sendi dan mengirimkannya ke aktuator Dynamixel.
