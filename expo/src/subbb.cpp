#include "../include/inverse.cpp"
#include "ros/ros.h"
#include <JetsonGPIO.h>
#include "std_msgs/String.h"
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/Int32.h>
#include "std_msgs/UInt16.h"           // Untuk pesan jarak
#include <std_msgs/UInt16MultiArray.h> // Menggunakan UInt16MultiArray
#include <math.h>
#include "std_msgs/Float32.h"
#include <csignal>
#include <thread>
#include <atomic>
#include <chrono>
#include <sstream>
#include <string>
#include <regex>
#include <ros/callback_queue.h>
#include <std_msgs/Float32MultiArray.h>

#define BUT_PIN 7  // Pin 37 adalah GPIO26
#define LED_PIN 17 // Pin 11 for the LED
// #define STOP_PIN 12               // Pin 32 adalah GPIO12
bool but = false;                 // Variabel untuk status tombol
bool stop_but = false;            // Variabel untuk status tombol stop
int button_press_count = 0;       // Penghitung tekanan tombol
ros::Time last_button_time;       // Waktu terakhir tombol ditekan
ros::Duration debounce_time(0.2); // Debounce selama 300ms
bool program_running = false;     // Status program berjalan
// Tambahkan variabel global baru setelah deklarasi variabel yang sudah ada
// int button_press_count = 0;       // Penghitung tekanan tombol (sudah ada)
// ros::Time last_button_time;       // Waktu terakhir tombol ditekan (sudah ada)
// ros::Duration debounce_time(0.2); // Debounce selama 200ms (sudah ada)
// bool program_running = false;     // Status program berjalan (sudah ada)
ros::Time start_time_53(0);
// Tambahkan variabel baru untuk double press detection
ros::Time first_press_time;             // Waktu tekanan pertama
ros::Duration double_press_window(0.5); // Jendela waktu untuk double press (500ms)
bool waiting_for_second_press = false;  // Status menunggu tekanan kedua
int step = 0;
int itung_gerak = 0;
static int maju_counter = 0;
int last_step = -1;
float centerX = 0.0;
float centerY = 0.0;
float confidence = 0.0;
float filteredWidth = 0.0;
float height = 0.0;
int status_sensor_ir = 1; // Default 1 (HIGH) artinya aman/tidak ada objek
int status_sensor_ir2 = 1;
float estimatedDistance = 0.0;
float adjustedDistance = 0.0;
bool korban_terdeteksi_global = false;
bool objek_terdeteksi = false;
bool korban_tergenggam = false;
ros::Time waktu_deteksi_terakhir = ros::Time(0);
///bool objek_terdeteksi = false;
bool case_aktif[11] = {true, false, false, false, false, false, false, false, false, false, false}; // Status awal: hanya case 0 aktif
// Variabel global untuk menyimpan perintah aktif dan data IMU
std::string current_command = "";
float imu_yaw = 0.0, imu_roll = 0.0, imu_pitch = 0.0;

ros::Publisher angle_pub[4];
// std::atomic<bool> running(true);
std::atomic<int> angles[4];

int mulai()
{
    int dxl_comm_result = COMM_TX_FAIL; // Communication result

    uint8_t dxl_error = 0; // Dynamixel error
    // Open port
    if (portHandler->openPort())
    {
        printf("Succeeded to open the port!\n");
    }
    else
    {
        printf("Failed to open the port!\n");
        printf("Press any key to terminate...\n");
        return 0;
    }

    // Set port baudrate
    if (portHandler->setBaudRate(BAUDRATE))
    {
        printf("Succeeded to change the baudrate!\n");
    }
    else
    {
        printf("Failed to change the baudrate!\n");
        printf("Press any key to terminate...\n");
        return 0;
    }

    // IC();
    for (int i = 0; i < 21; i++)
    {
        // Enable Dynamixel#1 Torque
        dxl_comm_result = packetHandler->write2ByteTxRx(portHandler, dxl_idku[i], ADDR_MX_TORQUE_ENABLE, TORQUE_ENABLE, &dxl_error);
        if (dxl_comm_result != COMM_SUCCESS)
        {
            printf("%s\n", packetHandler->getTxRxResult(dxl_comm_result));
        }
        else if (dxl_error != 0)
        {
            printf("%s\n", packetHandler->getRxPacketError(dxl_error));
        }
        else
        {
            printf("Dynamixel#%d has been successfully connected \n", dxl_idku[i]);
        }
    }

    setPosisiServoSync(19, 794, 20, 193);
    setPosisiServoSync(21, 512);
    // setPosisiServoSync(20, 193);

    siap();
    return 1;
}

void maju()
{
    printf("Robot bergerak maju\n");
    coba_majurintangan();
}
void maju_kiri()
{
    coba_maju1();
    printf("Robot bergerak maju\n");
}
void berhenti_robot()
{
    // printf("Robot berhenti untuk mempertahankan heading\n");
    siap();
}
void kiri_robot1()
{
    // printf("Robot berhenti untuk mempertahankan heading\n");
    coba_mundur();
}
void siaptangga()
{
    siap_tangga();
}
void kanan_robot1()
{
    // printf("Robot berputar ke kanan untuk mengoreksi heading\n");
    coba_maju();
}
void kanann_robot2()
{
    printf("Robot berputar ke kanan untuk mengoreksi heading\n");
    coba_maju2();
}
void maju_robot2()
{
    printf("Robot berputar ke kanan untuk mengoreksi heading\n");
    coba_majuv33();
}
void majulagii()
{
    coba_majuv();
}
void putar_kanan_robot1()
{
    printf("Robot berputar ke kanan untuk mengoreksi heading\n");
    coba_putar_kananv2();
}
void putar_kanan_robot()
{
    printf("Robot berputar ke kanan untuk mengoreksi heading\n");
    coba_putar_kananv3();
}
void putarkanavvn()
{
    coba_putar_kannav2();
}
void maju_robot1()
{
    printf("Robot berputar ke kiri untuk mengoreksi heading\n");
    coba_majuv3();
}
void majuu_korban32()
{
    coba_majuv32();
}
void coba_maju_korban2()
{
    coba_majuv37();
}
void mundur_korban32()
{
    mundurrv32();
}
void maju_korban34()
{
    coba_maju3();
}
void putar_kiri_robot1()
{
    printf("Robot berputar ke kanan untuk mengoreksi heading\n");
    coba_putar_kiriv2();
}
void putar_kiri_robot()
{
    printf("Robot berputar ke kanan untuk mengoreksi heading\n");
    coba_putar_kiriv3();
}   
void putar_kanankorban()
{
    putar_kanan_korban();
}
void putar_kanankorban3()
{
    putar_kanan_korban34();
}
void putar_kirikorban()
{
    putar_kiri_korban();
}
void putar_kirikorban3()
{
    putar_kiri_korban34();
}
void putarkirikorban32()
{
    putar_kiri_korban32();
}
void putarkanankorban32()
{
    putar_kanan_korban32();
}
void rintangan_1()
{
    coba_majurintangan1(); // perbaiki
}
void rintangan_kanan1()
{
    coba_rintangankanan1(); // perbaiki
}
void rintangan_kiri1()
{
    coba_rintangankiri1(); // perbaiki
}
void mundur_v4()
{
    coba_mundurv4();
}
void naik_tanggav1()
{
    tangga_korban4();
}
void naik_tangga()
{
    tanggav2();
}
void otw_angkat_korban()
{
    siap_angkat_korban();
}
void korban_5()
{
    maju_korban5();
}
void korbannn_34()
{
    maju_korban3dan4();
}
void imu_putar()
{
    imupid_jalanbiasa();
}
void imu_putar_kn()
{
    imupid_jalanrintangan();
}
void maju11()
{
    coba_maju11();
}
void putarkanan_tangga5()
{
    coba_putar_kananv35();
}
void putarkiri_tangga5()
{
    coba_putar_kiriv35();
}
void mundur4()
{
    coba_mundurv39();
}
void putar_kanan1_rintangan()
{
    putar_kanan_rintangan();
}
void putar_kiri1_rintangan()
{
    putar_kiri_rintangan();
}
void licin2()
{
    imupid_jalanlicin2();
}
void salam_expo()
{
    salam();
}
void start_salam()
{
    expo_start_salam_reverse();
}
void hormat_expo()
{
    hormat();
}
void jalanlicin()
{
    imupid_jalanlicin();
}
void turun(){
    eksekusi_body_turun();
}
void naik(){
    eksekusi_body_naik();
}
void tangga_roll(){
    tanggav2_with_roll();
}
void arm_turun() 
{
    setPosisiServoSync(19, 249, 20, 235);
}
void arm_naik() 
{
    setPosisiServoSync(19, 800, 20, 195);
}
void publishServoAngle(int id, float angle)
{
    std_msgs::Float32 msg;
    msg.data = angle;
    angle_pub[id].publish(msg);
    // ROS_INFO("Servo %d sudut dipublikasikan: %f", id + 1, msg.data);
}

void initGPIO()
{
    GPIO::setmode(GPIO::BCM);

    // With the hardware resistor, we only need to set the pin as an input.
    GPIO::setup(BUT_PIN, GPIO::IN);

    GPIO::setup(LED_PIN, GPIO::OUT, GPIO::LOW);
}

void updateButtonStatus()
{
    ros::Time current_time = ros::Time::now();

    if (GPIO::input(BUT_PIN) == GPIO::LOW) // LOW means the button is pressed
    {
        GPIO::output(LED_PIN, GPIO::HIGH);
        if ((current_time - last_button_time) > debounce_time) // Check debounce
        {

            last_button_time = current_time;

            program_running = !program_running; // Toggle program_running status

            if (program_running) // If the program is running, start from the beginning
            {
                printf("Button pressed. Robot starting from the beginning\n");
                step = 0;
                setPosisiServoSync(19, 794, 20, 193);
                siap();
                but = true;
                stop_but = false;
            }
            else // If the program is stopped
            {
                printf("Button pressed. Robot stopping\n");
                GPIO::output(LED_PIN, GPIO::LOW); // Turn off the LED
                but = false;
                stop_but = true;
                setPosisiServoSync(19, 794, 20, 240);
                publishServoAngle(0, 20);
                publishServoAngle(3, 30);
                publishServoAngle(2, 30);
                usleep(500000);
                siap();
            }
        }
    }
}

void imuCallback(const std_msgs::Int32MultiArray::ConstPtr &msg)
{
    if (msg->data.size() >= 3)
    {
        imu_yaw = msg->data[0];
        imu_roll = msg->data[1];
        imu_pitch = msg->data[2];

        // printf("\r[IMU MONITOR] Yaw: %.1f | Roll: %.1f | Pitch: %.1f", imu_yaw, imu_roll, imu_pitch);
        // fflush(stdout);
    }
}
#define BAL_SWAP_AXES 0   // ubah ke 1 kalau "roll" IMU ternyata pitch bodi (dan sebaliknya)
#define BAL_TEST_SIAP true 
#define BAL_TEST_FLAT    1
#define BAL_TEST_CYCLES  20
// float roll_medan = bal_roll_deg.load() - ax_roll.cmd * bal_prof->gain;
void bal_load_params()
{
    float v; int e;
    if (ros::param::get("/bal/kp_roll",  v)) ax_roll.kp  = v;
    if (ros::param::get("/bal/ki_roll",  v)) ax_roll.ki  = v;
    if (ros::param::get("/bal/kd_roll",  v)) ax_roll.kd  = v;
    if (ros::param::get("/bal/kp_pitch", v)) ax_pitch.kp = v;
    if (ros::param::get("/bal/ki_pitch", v)) ax_pitch.ki = v;
    if (ros::param::get("/bal/kd_pitch", v)) ax_pitch.kd = v;
    if (ros::param::get("/bal/enable",   e)) {
        if (e != bal_ab_rt.load()) printf("[BAL] enable -> %d\n", e);
        bal_ab_rt = e;
    }
}
void imuFCallback(const std_msgs::Float32MultiArray::ConstPtr &msg)
{
    if (msg->data.size() < 3) return;
#if BAL_SWAP_AXES
    bal_roll_deg  = msg->data[2];
    bal_pitch_deg = msg->data[1];
#else
    bal_roll_deg  = msg->data[1];
    bal_pitch_deg = msg->data[2];
#endif
    bal_last_imu_time = bal_now();
    bal_imu_seq++;                      // <-- BARU, harus setelah baris di atas
static int pc = 0;
if (++pc % 25 == 0) bal_load_params();   // ~2 Hz, jalan di thread IMU sehingga tidak ikut terblokir gerakan kaki
}
void footForceCallback(const std_msgs::Float32MultiArray::ConstPtr &msg)
{
    if (msg->data.size() < 6) return;
    for (int i = 0; i < 6; i++) foot_raw[i] = msg->data[i];
    foot_last_time = bal_now();
}
void distanceCallback(const std_msgs::UInt16MultiArray::ConstPtr &msg)
{
    if (msg->data.size() >= 4)
    {
        Sensor_1 = msg->data[0];
        Sensor_2 = msg->data[1];
        Sensor_3 = msg->data[2];
        Sensor_4 = msg->data[3];
    }
}
void irCallback(const std_msgs::Int32MultiArray::ConstPtr &msg)
{
    if (msg->data.size() >= 2)
    {
        status_sensor_ir = msg->data[0];  // Data dari IR_PIN_1
        status_sensor_ir2 = msg->data[1]; // Data dari IR_PIN_2
    }
}
// Variabel penyimpan posisi Z bodi saat ini (Awal berdiri netral Z = -80)
// Setiap kali tombol ditekan, tinggi berubah 5mm
static float z_bodi_statis = -80.0;
void manualCommandCallback(const std_msgs::String::ConstPtr &msg)
{
    std::string data = msg->data;
    ROS_INFO("[RAW DATA INCOMING]: %s", data.c_str());

    // PERIKSA SENSITIVITAS KATA HORMAT (DENGAN CONVERT KE LOWERCASE)
    std::string lowerData = data;
    std::transform(lowerData.begin(), lowerData.end(), lowerData.begin(), ::tolower);

    if (lowerData.find("hormat") != std::string::npos)
    {
        ROS_INFO("==========================================");
        ROS_INFO(">>> BERHASIL DETEKSI HORMAT! MATIKAN CAPIT, JALANKAN HORMAT <<<");
        ROS_INFO("==========================================");
        arm_turun();
        return; // LANGSUNG KELUAR AGAR TIDAK MASUK KE IF LAIN
    }

    // =========================================================================
    // 2. TOMBOL ACTION MANUAL
    // =========================================================================
    else if (data.find("ACTION 1") != std::string::npos) 
    {
        ROS_INFO("Eksekusi ACTION 1: Arm Turun & Buka Capit (35 Deg)");
        arm_turun();
        publishServoAngle(0, 35);
    }
    else if (data.find("ACTION 2") != std::string::npos) 
    {
        ROS_INFO("Eksekusi ACTION 2: Arm Turun & Jepit Capit (5 Deg)");
        publishServoAngle(0, 5);
        usleep(500000);
        arm_naik();
    }

    // =========================================================================
    // 3. KENDALI TINGGI BODI
    // =========================================================================
    else if (data.find("NAIK") != std::string::npos) 
    {
        eksekusi_body_naik();
        ROS_INFO("[BODI NAIK] Z Sekarang: %f", bodi_z_saat_ini);
    }
    else if (data.find("TURUN") != std::string::npos) 
    {
        eksekusi_body_turun();
        ROS_INFO("[BODI TURUN] Z Sekarang: %f", bodi_z_saat_ini);
    }

    // =========================================================================
    // 4. KENDALI NAVIGASI & ROTASI (MAJU, MUNDUR, KIRI, KANAN)
    // =========================================================================
    else if (data.find("PUTAR_KANAN") != std::string::npos)
    {
        putar_kanan_korban();
    }
    else if (data.find("PUTAR_KIRI") != std::string::npos)
    {
        putar_kiri_korban();
    }
    else if (data.find("MAJU") != std::string::npos)
    {
        coba_majuv3();
    }
    else if (data.find("MUNDUR") != std::string::npos)
    {
        coba_mundurv3();
    }
    else if (data.find("KIRI") != std::string::npos)
    {
        coba_maju3();
    }
    else if (data.find("KANAN") != std::string::npos)
    {
        coba_maju();
    }
}
void prosesLogika()
{

     if (!program_running)
    {
        // balance_enabled = BAL_AB_MODE;
        balance_enabled = bal_ab_rt.load();
        bal_profile_set(BAL_P_STAND);   // <-- BARU
        berhenti_robot();
        return;
    }
    // balance_enabled = bal_ab_rt;
    balance_enabled = bal_ab_rt.load();
    // balance_enabled = BAL_AB_MODE;      // <-- ganti "balance_enabled = true;"
    
    if (step != last_step)
    {
        if (last_step >= 0) bal_stat_print(last_step);
        bal_stat_reset();  
        bal_profile_set(bal_profile_for_step(step));   // <-- BARU (gantikan baris bal_gain = ...)
        if (step == 8 || step == 14 || step == 18 || step == 27 || step == 29 || step == 32 || step == 35 || step == 38 || step == 41 || step == 52 || step == 70 || step == 60)
        {
            itung_gerak = 0;
        }
        // if (step == 38){
        //     maju_counter = 0;
        // }
        last_step = step;
    }
    float roll_medan = 0.0f;  
    switch (step)
    {
    case 0:

        if (but)
        {
            // balancing_body(imu_pitch, imu_roll);
            step = BAL_TEST_FLAT ? 1 : 7;
            // printf("Mode Balancing Aktif | Pitch: %.2f | Roll: %.2f\n", imu_pitch, imu_roll);
            printf("Tombol ditekan, robot mulai case1\n");
        }
        publishServoAngle(0, 20);
        publishServoAngle(3, 25);
        publishServoAngle(2, 25);
        usleep(500000);
        break;
    case 1:
        setpoint = -90;
        nilai_sensor = imu_yaw;
        kalkulasi_PID();
        // printf("Hasil PID: %.2f\n", hasil_PID);
        if (fabs(hasil_PID) < 8)
        {
            coba_maju();
            if (Sensor_1 > 425)
            {
                step = 2;
                printf("robot bergerak case2\n");
            }
        }
        else
        {
            imupid_jalanbiasa();
        }
        break;
    case 2:
        coba_mundurv3();
        if (Sensor_3 <= 80) //80
        {
            step = 3;
            printf("robot bergerak case3\n");
        }
        break;
    case 3:
        if (centerX == 0)
        {
            siap();
            printf("Robot diam3\n");
        }
        else if (centerX < 320)
        {
            putar_kiri_korban();
            printf("Robot kekiri3\n");
        }
        else if (centerX > 480)
        {
            putar_kanan_korban();
            printf("Robot kanan3\n");
        }
        else
        {
            coba_majuv3();
            printf("Robot maju3\n");
        }
        if (Sensor_3 > 80 && Sensor_3 < 120)
        {
            printf("case4\n");
            step = 4;
        }
        break;
    case 4:
        static ros::Time start_time_5; // Waktu awal untuk delay
        publishServoAngle(0, 30);
        usleep(100000);
        setPosisiServoSync(19, 249, 20, 235);
        printf("Robot berada dalam posisi case 4\n");
        // Inisialisasi waktu saat pertama kali masuk case 4
        if (start_time_5.isZero())
            start_time_5 = ros::Time::now();
        // Cek apakah sudah 3 detik
        if ((ros::Time::now() - start_time_5).toSec() >= 0.2)
        {
            step = 5;                    // Pindah ke case 5
            start_time_5 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke case 5\n");
        }
        break;
    case 5:
        if (centerX == 0)
        {
            siap();
            printf("Robot diam5\n");
        }
        else if (centerX < 300)
        {
            // yang bener
            putar_kiri_korban();
            printf("Robot kekiri5\n");
        }
        else if (centerX > 460)
        {
            // yang bener
            putar_kanan_korban();
            printf("Robot kanan5\n");
        }
        else
        {
            coba_majuv3();
            printf("Robot maju5\n");
            for (int i = 0; i < 5; i++)
            {
                coba_majuv3();
            }
            usleep(100000);
            publishServoAngle(0, 1);
            usleep(100000);
            for (int i = 0; i < 6; i++)
            {
                coba_mundurv3();
            }
            printf("Robot mundur setelah dapat korban1\n");
            step = 6;
        }
        break;

     case 6:
        static ros::Time start_time_11; // Waktu awal untuk delay
        setPosisiServoSync(19, 800, 20, 195);
        printf("Robot berada dalam posisi case6\n");
        // Inisialisasi waktu saat pertama kali masuk case 7
        if (start_time_11.isZero())
            start_time_11 = ros::Time::now();
        // // Cek apakah sudah 3 detik
        if ((ros::Time::now() - start_time_11).toSec() >= 0.2)
        {
            // step = 7;                     // Pindah ke gerakan berikutnya
            start_time_11 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("case7\n");
        }
        break;

    case 7:
        if (imu_yaw >= 90 && imu_yaw <= 250)
        {
            printf("Koreksi arah: Robot berputar ke kanancase7\n");
            putar_kanan_rintangan();
        }
        else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase7\n");
            putar_kiri_rintangan();
        }
        else
        {
            printf("Robot maju rintangan dengan arah luruscase7\n");
            coba_majurintangan();
        }
        
        roll_medan = bal_roll_deg.load() - ax_roll.cmd * bal_prof->gain;   // <-- TAMBAH
        printf("[TRIGGER7] roll_medan %.1f | imu_roll %.0f\n", roll_medan, imu_roll);   // <-- TAMBAH

        if ((imu_roll >= 226 && imu_roll <= 235) ||
            (imu_roll >= 10 && imu_roll <= 18) ||
            (roll_medan >= 10.0f && roll_medan <= 26.0f))      // <-- ubah 18 menjadi 26
        {
            step = 8;
            break;
        }
        break;
    case 8:
        if (imu_yaw >= 90 && imu_yaw <= 240)
        {
            printf("Koreksi arah: Robot berputar ke kanancase8\n");
            coba_rintangankanan1();
        }
        else if ((imu_yaw >= 292 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase8\n");
            coba_rintangankiri1();
        }
        else
        {
            printf("Robot berada dalam heading yang benar, maju rintangancase8\n");
            coba_majurintangan1();
            itung_gerak++;
        }
        if (itung_gerak >= 12)
        {
            step = 9;
        }
        else
        {
            step = 8;
        }

        break;
    case 9:
        setpoint = 30;
        nilai_sensor = imu_yaw;
        kalkulasi_PID();
        printf("Hasil PID: %.2f\n", hasil_PID);
        if (fabs(hasil_PID) < 5)
        {
            step = 10;
            printf(" robot bergerak case10\n");
            case_aktif[1] = false; // Matikan case 1
            case_aktif[2] = true;  // Aktifkan case 2
            // }
        }
        else
        {
            imupid_jalanrintangan();
        }

        break;
    case 10:
        if (Sensor_4 >= 70 && Sensor_4 <= 220)
        {
            coba_mundurv4();
            printf("Robot melakukan koreksi dengan mundur case10\n");
        }
        else if (Sensor_4 > 220)
        {
            step = 11;
            printf("Robot case11\n");
        }
        else if (Sensor_4 >= 230 && Sensor_4 <= 260)
        {
            coba_majuv3();
        }
        break;
    case 11:
        static ros::Time start_time_6; // Waktu awal untuk delay
        setPosisiServoSync(19, 300, 20, 250);
        usleep(200000);
        translasi_body_kanan(ultra_slow, 30000);
        printf("Robot berada dalam posisi case11\n");
        if (start_time_6.isZero())
            start_time_6 = ros::Time::now();

        // Cek apakah sudah 3 detik
        if ((ros::Time::now() - start_time_6).toSec() >= 0.2)
        {
            step = 12;                   // Pindah ke gerakan berikutnya
            start_time_6 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("robot ke case 12\n");
        }
        break;
    case 12:
        static ros::Time start_time_33; // Waktu awal untuk delay
        publishServoAngle(0, 30);
        usleep(500000);
        setPosisiServoSync(19, 794, 20, 193);
        printf("Robot berada dalam posisi case12\n");

        if (start_time_33.isZero())
            start_time_33 = ros::Time::now();

        if ((ros::Time::now() - start_time_33).toSec() >= 0.2)
        {
            step = 13;                    // Pindah ke gerakan berikutnya
            start_time_33 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("robot ke case 13\n");
        }
        break;   
    case 13:
        coba_putar_kiriv2();
        printf("Robot berada dalam posisi case13\n");
        if (imu_yaw >= 0 && imu_yaw <= 30)
        {
            step = 14;
        }
        break;
    ////////////////////////////////////////////// case korban 2 /////////////////////////////////
    case 14:
        if (imu_yaw >= 280 && imu_yaw <= 350)
        {
            printf("Koreksi arah: Robot berputar ke kanancase14\n");
            coba_putar_kannav2();
        }
        else if (imu_yaw >= 10 && imu_yaw <= 90)
        {
            printf("Koreksi arah: Robot berputar ke kiricase14\n");
            coba_putar_kiriv2();
        }
        else
        {
            if (Sensor_4 > 150)
            {
                printf("Koreksi Jarak: Mendekat (Sensor_4: %d), Majuv3...\n", Sensor_4);
                coba_majuv3();
            }
            else
            {
                printf("Jarak sudah OK (<= 150), Maju Rintangan & Hitung_gerak Langkah (S4: %d)\n", Sensor_4);
                coba_maju3();
                itung_gerak++;
            }
        }
        if (itung_gerak >= 3)
        {
            printf("Sudah 3 langkah utama, memantau Sensor_2 untuk finish...\n");

            if ((Sensor_2 >= 400 && Sensor_2 <= 470) || (Sensor_2 >= 385))
            {
                printf("KONDISI SELESAI: Pindah ke case 15\n");
                step = 15;
            }
            else
            {
                step = 14;
            }
        }
        else
        {
            step = 14; // Tetap di 14 karena itung_gerak belum sampai 3
        }
        break;
    case 15:
        coba_putar_kiriv2();
        printf("Robot sedang melakukan case16\n");
        if (imu_yaw >= 160 && imu_yaw <= 198)
        {
            step = 16;
        }
        break;
    case 16:
        if (centerX == 0)
        {
            putar_kanan_korban32();
            printf("Robot nyari2\n");
        }
        else if (centerX < 320)
        {
            putar_kiri_korban32();
            printf("Robot kekiri2\n");
        }
        else if (centerX > 480)
        {
            putar_kanan_korban32();
            printf("Robot kanan2\n");
        }
        else
        {
            coba_majuv32();
            printf("Robot majukorban2\n");
        }
        if (Sensor_3 >= 65 && Sensor_3 <= 100)
        {
            coba_majuv32();
        }
        else if (Sensor_3 >= 170 && Sensor_3 <= 260)
        {
            mundurrv32();
        }
        else if (Sensor_3 >= 100 && Sensor_3 <= 170)
        {
            coba_majuv32();
            step = 17;
        }
        break;
    case 17:
        static ros::Time start_time_1;
        publishServoAngle(0, 35);
        usleep(500000); // Tunggu sebentar untuk memastikan servo mulai bergerak
        setPosisiServoSync(19, 260, 20, 260);
        printf("Robot berada dalam posisi siapcase17\n");

        if (start_time_1.isZero())
            start_time_1 = ros::Time::now();

        if ((ros::Time::now() - start_time_1).toSec() >= 0.2)
        {
            step = 18;                   // Pindah ke gerakan berikutnya
            start_time_1 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("robot ke case 18\n");
        }
        break;
    case 18:
        if (centerX == 0)
        {
            putar_kiri_korban32();
            printf("Robot nyari2\n");
        }
        else if (centerX < 320)
        {
            putar_kiri_korban32();
            printf("Robot kekiri2\n");
        }
        else if (centerX > 480)
        {
            putar_kanan_korban32();
            printf("Robot kanan2\n");
        }
        else
        {
            coba_majuv32();
            itung_gerak++;
            printf("Robot majukorban2\n");
        }
        if (itung_gerak >= 8)
        {
            step = 70;
        }
        else
        {
            step = 18;
        }
        break;
    case 70:
        publishServoAngle(0, 3);
        usleep(100000);
        for (int i = 0; i < 5; i++)
        {
            mundurrv32();
            step = 19;
        }
        break;
    case 19:
        static ros::Time start_time_16;
        setPosisiServoSync(19, 794, 20, 193);
        printf("Robot berada dalam posisi case19\n");
        if (start_time_16.isZero())
            start_time_16 = ros::Time::now();

        // Cek apakah sudah 3 detik
        if ((ros::Time::now() - start_time_16).toSec() >= 0.2)
        {
            step = 20;                    // Pindah ke gerakan berikutnya
            start_time_16 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("robot kecase 20\n");
        }
        break;
    case 20:
        coba_putar_kananv2();
        if (imu_yaw >= 230 && imu_yaw <= 260)
        {
            step = 21;
        }
        break;
    case 21:
        setpoint = -70;
        nilai_sensor = imu_yaw;
        kalkulasi_PID();
        printf("Hasil PID: %.2f\n", hasil_PID);
        if (fabs(hasil_PID) < 5)
        {
            step = 22;
            printf("robot bergerak case21\n");
            case_aktif[1] = false; // Matikan case 1
            case_aktif[2] = true;  // Aktifkan case 2
        }

        else
        {
            imupid_jalanlicin();
        }
        break;
    case 22:
        coba_majuv37();
        if (Sensor_4 <= 395)
        {
            translasi_body_kiri(ultra_slow, 30000);
            step = 23;
        }
        break;
    case 23:
        static ros::Time start_time_23; // Waktu awal untuk delay
        setPosisiServoSync(19, 400, 20, 330);
        printf("Robot berada dalam posisi case23\n");

        if (start_time_23.isZero())
            start_time_23 = ros::Time::now();

        if ((ros::Time::now() - start_time_23).toSec() >= 0.2)
        {
            step = 24;                    // Pindah ke gerakan berikutnya
            start_time_23 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("robot ke case 24\n");
        }
        break;
    case 24:
        static ros::Time start_time_24; // Waktu awal untuk delay
        publishServoAngle(0, 30);
        usleep(500000);
        setPosisiServoSync(19, 794, 20, 193);
        printf("Robot berada dalam posisi siapcase25\n");
        if (start_time_24.isZero())
            start_time_24 = ros::Time::now();
        if ((ros::Time::now() - start_time_24).toSec() >= 0.8)
        {
            step = 25;
            // step = 23;                  // Pindah ke gerakan berikutnya
            start_time_24 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv25\n");
        }
        printf("kecase 25\n");
        break;

    case 25:
        setpoint = -119;
        nilai_sensor = imu_yaw;
        kalkulasi_PID();
        printf("Hasil PID: %.2f\n", hasil_PID);
        if (fabs(hasil_PID) < 5)
        {
            //step = 26;
            printf("robot bergerak case26\n");
            case_aktif[1] = false; // Matikan case 1
            case_aktif[2] = true;  // Aktifkan case 2
        }

        else
        {
            imupid_jalanlicin();
        }
        break;
    case 26:
        coba_majuv37();
        if (Sensor_4 <= 180)
        {
            printf("robot bergerak case27\n");
            step = 27;
        }
        break;
    case 27:
        if (imu_yaw >= 90 && imu_yaw <= 260)
        {
            printf("Koreksi arah: Robot berputar ke kanancase27\n");
            coba_putar_kananv2();
        }
        else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase27\n");
            coba_putar_kiriv2();
        }
        else
        {
            // itung = 0;
            coba_maju11();
            printf("Robot sedang melakukan case28\n");
            itung_gerak++;
        }
        if (itung_gerak >= 5)
        {
            step = 28;
        }
        else
        {
            step = 27;
        }
        break;
    case 28:
        if (imu_yaw >= 90 && imu_yaw <= 260)
        {
            printf("Koreksi arah: Robot berputar ke kanancase28\n");
            coba_putar_kananv2();
        }
        else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase28\n");
            coba_putar_kiriv2();
        }
        else
        {
            coba_mundurv4();
            printf("Robot sedang melakukan case29\n");
        }
        if ((Sensor_3 >= 190 && Sensor_3 <= 210) || (Sensor_4 >= 390)) //(Sensor_3 >= 210 && Sensor_3 <= 230) || (Sensor_4 >= 360)
        {
            step = 29;
        }
        break;
    case 29:
        if (imu_yaw >= 90 && imu_yaw <= 260)
        {
            printf("Koreksi arah: Robot berputar ke kanancase29\n");
            coba_putar_kananv3();
        }
        else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase29\n");
            coba_putar_kiriv3();
        }
        else
        {
            coba_maju1();
            printf("coba maju case29\n");
            setPosisiServoSync(21, 675);
            itung_gerak++;
        }
        if (itung_gerak >= 5) // 13 //6
        {
            step = 30;
            printf("itung selesai30\n");
        }
        else
        {
            step = 29;
        }
        break;
        ///////////////////////////////////////////// case korban 3 dan 4 //////////////////////////////////////
    case 30:
        if (centerX == 0)
        {
            putar_kiri_korban34();
            printf("Robot korban 3\n");
        }
        else if (centerX < 320)
        {
            putar_kiri_korban34();
            printf("Robot putar_kiri_korban34\n");
        }
        else if (centerX > 480)
        {
            putar_kanan_korban34();
            printf("Robot putar_kanan_korban34\n");
        }
        else
        {
            maju_korban3dan4();
            printf("Robot maju_korban3dan4\n");
            if (Sensor_3 > 150)
            {
                printf("Obstacle terdeteksi, pindah ke case 31\n");
                step = 31;
            }
        }
        break;
    case 31:
        static ros::Time start_time_a;
        publishServoAngle(0, 24);
        usleep(500000); // Tunggu sebentar untuk memastikan servo mulai bergerak
        setPosisiServoSync(19, 300, 20, 300);
        printf("Robot berada dalam posisi siapcase31\n");

        if (start_time_a.isZero())
            start_time_a = ros::Time::now();

        if ((ros::Time::now() - start_time_a).toSec() >= 0.2)
        {
            step = 32;                   // Pindah ke gerakan berikutnya
            start_time_a = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("kecase 32\n");
        }
        break;
    case 32:
        if (centerX == 0)
        {
            putar_kanan_korban34();
            printf("Robot CNTER0\n");
        }
        else if (centerX < 320)
        {
            putar_kiri_korban34();
            printf("Robot putar_kiri_korban34\n");
        }
        else if (centerX > 480)
        {
            putar_kanan_korban34();
            printf("Robot putar_kanan_korban34\n");
        }
        else
        {
            maju_korban3dan4();
            itung_gerak++;
        }
        if (itung_gerak >= 6) // 13 //6
        {
            step = 33;
            printf("itung selesai33\n");
        }
        else
        {
            step = 32;
        }
        break;
    case 33:
        static ros::Time start_time_53; // Waktu awal untuk delay
        static int itung_gerak = 0;           // KUNCI 1: Harus STATIC agar nilainya tidak reset ke 0 tiap loop
        static bool init_servo = false; // KUNCI 2: Agar setup servo di awal cuma jalan SEKALI

        // Setup gerakan awal servo (Hanya dieksekusi sekali saat pertama kali masuk case 33)
        if (!init_servo)
        {
            publishServoAngle(0, 3);
            usleep(800000);
            setPosisiServoSync(21, 675);
            setPosisiServoSync(19, 800, 20, 195);
            usleep(500000);
            publishServoAngle(2, 40);
            usleep(500000);
            printf("Robot berada dalam posisi siap case33\n");
            init_servo = true;
            start_time_53 = ros::Time::now(); // Mulai hitung delay setelah servo siap
        }

        if ((ros::Time::now() - start_time_53).toSec() >= 0.2)
        {
            // // Ambil data IMU terbaru di setiap iterasi loop
            // ros::spinOnce();

            if (imu_yaw >= 90 && imu_yaw <= 260)
            {
                printf("Koreksi arah saat mundur: Robot berputar ke kanan | IMU: %f\n", imu_yaw);
                coba_putar_kananv3();
                // usleep(200000); // Beri jeda sedikit agar gerakan putar selesai dilakukan
            }
            else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
            {
                printf("Koreksi arah saat mundur: Robot berputar ke kiri | IMU: %f\n", imu_yaw);
                coba_putar_kiriv3();
                // usleep(200000); // Beri jeda sedikit agar gerakan putar selesai dilakukan
            }
            else
            {
                printf("Arah lurus, robot mundur ke-%d | IMU: %f\n", itung_gerak + 1, imu_yaw);
                coba_mundurv39();
                itung_gerak++;
                // usleep(500000); // Jeda penting agar langkah mundur selesai sebelum dicek lagi
            }

            // Pengecekan target batas langkah
            if (itung_gerak >= 9)
            {
                printf("Robot mundur setelah dapat korban33\n");

                // RESET SEMUA VARIABEL STATIC SEBELUM PINDAH STEP!
                itung_gerak = 0;
                init_servo = false;
                start_time_53 = ros::Time(0);

                step = 34; // Pindah ke gerakan berikutnya
                printf("Delay 3 detik selesai, pindah ke 34\n");
                printf("itung selesai33\n");
            }
            else
            {
                step = 33; // Tetap di case ini untuk iterasi langkah berikutnya
            }
        }
        break;
    case 34:
        static ros::Time start_time_111;
        publishServoAngle(2, 3);
        usleep(500000);
        publishServoAngle(0, 40);
        usleep(500000);
        setPosisiServoSync(21, 360);
        printf("Robot berada dalam posisi case34\n");

        if (start_time_111.isZero())
            start_time_111 = ros::Time::now();

        if ((ros::Time::now() - start_time_111).toSec() >= 0.2)
        {
            if (status_sensor_ir == 0) // LOW = Terdeteksi ada objek di gripper
            {
                korban_tergenggam = true;
                printf("[LOGIKA IR1] Korban BERHASIL dicapit! Flag disimpan.\n");
            }
            else // HIGH = Gripper kosong
            {
                korban_tergenggam = false;
                printf("[LOGIKA IR1] Gripper KOSONG / Luput! Flag disimpan.\n");
            }
            step = 35;                     // Robot TETAP lanjut ke case 35 sesuai keinginanmu
            start_time_111 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay selesai, lanjut menjalankan urutan case 35...\n");
        }
        break;
    case 35:
        if (imu_yaw >= 90 && imu_yaw <= 260)
        {
            printf("Koreksi arah: Robot berputar ke kanancase35\n");
            coba_putar_kananv3();
        }
        else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase35\n");
            coba_putar_kiriv3();
        }
        else
        {
            coba_maju1();
            printf("coba maju case36\n");
            itung_gerak++;
        }
        if (itung_gerak >= 2)
        {
            // 540
            if (Sensor_2 >= 500)
            {
                step = 36;
            }
            else
            {
                step = 35;
            }
        }
        break;
    case 36:
        if (centerX == 0)
        {
            putar_kiri_korban34();
            printf("Objek tidak terlihat, mencari36...\n");
        }
        else if (centerX < 320)
        {
            putar_kiri_korban34();
            printf("Robot koreksi kiri36\n");
        }
        else if (centerX > 480)
        {
            putar_kanan_korban34();
            printf("Robot koreksi kanan36\n");
        }
        else
        {
            if (Sensor_3 <= 180)
            {
                printf("Target tercapai (S3: %d), lanjut ke case 37\n", Sensor_3);
                step = 37;
            }
            else if (Sensor_3 > 180 && Sensor_3 <= 300) // Ganti batas atas sesuai kebutuhan
            {
                printf("Sensor besar (%d), mundur dulu...\n", Sensor_3);
                coba_mundurv39();
            }
            else
            {
                printf("Mendekati target...\n");
                maju_korban3dan4();
            }
        }
        break;
    case 37:
        static ros::Time start_time_d;
        publishServoAngle(0, 27);
        usleep(500000); // Tunggu sebentar untuk memastikan servo mulai bergerak
        setPosisiServoSync(19, 300, 20, 320);
        printf("Robot berada dalam posisi siapcase38\n");

        if (start_time_d.isZero())
            start_time_d = ros::Time::now();

        if ((ros::Time::now() - start_time_d).toSec() >= 0.2)
        {
            step = 38;                   // Pindah ke gerakan berikutnya
            start_time_d = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv38\n");
        }
        break;
    case 38:
        if (centerX == 0)
        {
            putar_kanan_korban34();
            printf("Robot diam38\n");
        }
        else if (centerX < 320)
        {
            putar_kiri_korban34();
            printf("Robot kekiri38\n");
        }
        else if (centerX > 480)
        {
            putar_kanan_korban34();
            printf("Robot kanan38\n");
        }
        else
        {
            maju_korban3dan4();
            itung_gerak++;
            printf("Robot mundur setelah dapat korban\n");
            setPosisiServoSync(21, 360);
        }
        if (itung_gerak >= 9) // 13
        {
            step = 39;
            printf("itung selesai ke case 39\n");
        }
        else
        {
            step = 38;
        }
        break;
    case 39:
        static ros::Time start_time_f;
        usleep(500000);
        publishServoAngle(0, 3);
        usleep(500000);
        setPosisiServoSync(19, 800, 20, 195);
        usleep(500000);
        publishServoAngle(3, 50);
        usleep(500000);
        printf("Robot berada dalam posisi case39\n");

        if (start_time_f.isZero())

            start_time_f = ros::Time::now();

        if ((ros::Time::now() - start_time_f).toSec() >= 0.2)
        {
            for (int i = 0; i < 9; i++)
            {
                coba_mundurv39();
            }
            step = 40;                   // Pindah ke gerakan berikutnya
            start_time_f = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv40\n");
        }
        break;
    case 40:
        static ros::Time start_time_g;
        publishServoAngle(3, 3);
        usleep(500000);
        publishServoAngle(0, 50);
        usleep(500000);
        setPosisiServoSync(19, 800, 20, 280);
        printf("Robot berada dalam posisi case40\n");

        if (start_time_g.isZero())
            start_time_g = ros::Time::now();

        if ((ros::Time::now() - start_time_g).toSec() >= 0.2)
        {
            if (status_sensor_ir2 == 0) // LOW = Terdeteksi ada objek di gripper
            {
                korban_tergenggam = true;
                printf("[LOGIKA IR2] Korban BERHASIL dicapit! Flag disimpan.\n");
            }
            else // HIGH = Gripper kosong
            {
                korban_tergenggam = false;
                printf("[LOGIKA IR2] Gripper KOSONG / Luput! Flag disimpan.\n");
            }
            step = 41;                   // Robot TETAP lanjut ke case 35 sesuai keinginanmu
            start_time_g = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay selesai, lanjut menjalankan urutan case 35...\n");
        }
        break;
    case 41:
        if (imu_yaw >= 90 && imu_yaw <= 260)
        {
            printf("Koreksi arah: Robot berputar ke kanancase41\n");
            coba_putar_kananv35();
        }
        else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase41\n");
            coba_putar_kiriv35();
        }
        else
        {
            coba_maju1();
            printf("coba maju case41\n");
            itung_gerak++;
        }
        // if ((Sensor_1 < 190) || (Sensor_1 < 260) || (Sensor_1 < 450) || (Sensor_1 < 305) || (Sensor_1 < 350)) //|| (Sensor_1 >= 230)
        // {
        //     step = 61;
        // }

        if (itung_gerak >= 3) // 18
        {
            step = 42;
            printf("itung selesai ke 42\n");
        }
        else
        {
            step = 41;
        }
        break;
    case 42:
        coba_maju1();
        if ((Sensor_1 < 190) || (Sensor_1 < 260) || (Sensor_1 < 450) || (Sensor_1 < 305) || (Sensor_1 < 350) || (Sensor_1 <= 80)) //|| (Sensor_1 >= 230)
        {
            if (korban_tergenggam == true)
            {
                printf("[TRANSISI] Korban ada. Lanjut ke case 43.\n");
                setPosisiServoSync(21, 680);
                step = 43;
            }
            else
            {
                printf("[TRANSISI] Korban tidak ada (gagal di case 34). LONCAT ke case 49!\n");
                step = 49;
            }
        }
        break;
        ////////////////////////////////////////////////coba dulu///////////////////////////////////////////
    case 43:
        setpoint = 125;
        nilai_sensor = imu_yaw;
        kalkulasi_PID();
        printf("Hasil PID case 43: %.2f\n", hasil_PID);
        if (fabs(hasil_PID) < 5)
        {
            step = 44;
            printf("Sensor_1 > 360, robot bergerak case44\n");
            case_aktif[1] = false; // Matikan case 1
            case_aktif[2] = true;  // Aktifkan case 2
        }
        else
        {
            imupid_jalanlicin2();
        }
        break;
    case 44:
        if (Sensor_4 >= 100 && Sensor_4 <= 250)
        {
            coba_mundurv4();
            printf("Robot melakukan koreksi dengan mundur case45\n");
        }
        else if (Sensor_4 >= 270)
        {
            step = 45;
        }
        break;
    case 45:
        static ros::Time start_time_h; // Waktu awal untuk delay
        usleep(500000);
        setPosisiServoSync(21, 680);
        usleep(500000);
        setPosisiServoSync(19, 779, 20, 160);
        usleep(500000);
        publishServoAngle(2, 40);
        usleep(500000);
        printf("Robot berada dalam posisi case45\n");
        if (start_time_h.isZero())
            start_time_h = ros::Time::now();
        if ((ros::Time::now() - start_time_h).toSec() >= 0.2)
        {
            step = 46;                   // Pindah ke gerakan berikutnya
            start_time_h = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv46\n");
        }
        break;
    case 46:
        static ros::Time start_time_i; // Waktu awal untuk delay
        publishServoAngle(0, 2);
        usleep(500000);
        setPosisiServoSync(19, 400, 20, 330);
        usleep(500000);
        publishServoAngle(0, 50);
        usleep(500000);
        setPosisiServoSync(21, 512);
        printf("Robot berada dalam posisi case46\n");

        if (start_time_i.isZero())
            start_time_i = ros::Time::now();

        if ((ros::Time::now() - start_time_i).toSec() >= 0.2)
        {
            step = 47;                   // Pindah ke gerakan berikutnya
            start_time_i = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv47\n");
        }
        break;
    case 47:
        static ros::Time start_time_j; // Waktu awal untuk delay
        setPosisiServoSync(19, 794, 20, 240);
        printf("Robot berada dalam posisi case47\n");

        if (start_time_j.isZero())
            start_time_j = ros::Time::now();

        if ((ros::Time::now() - start_time_j).toSec() >= 0.2)
        {
            step = 48;                   // Pindah ke gerakan berikutnya
            start_time_j = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv48\n");
        }
        break;
    case 48:
        coba_putar_kananv2();
        if (imu_yaw >= 250 && imu_yaw <= 275)
        {
            step = 49;
            printf("Robot berada dalam posisi case48\n");
        }
        break;
    case 49:
        printf("[DEBUG] Sekarang Robot Berada di CASE 49\n");
        if (imu_yaw >= 90 && imu_yaw <= 260)
        {
            printf("Koreksi arah: Robot berputar ke kanancase49\n");
            coba_putar_kananv35();
        }
        else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase49\n");
            coba_putar_kiriv35();
        }
        else
        {
            coba_majuv();
            printf("Robot sedang melakukan case49\n");
        }
        if (Sensor_4 >= 100 && Sensor_3 >= 460) /// sensor_4 >= 260 && Sensor_3 >= 390
        {
            coba_mundurv39();
        }
        else if (Sensor_4 <= 240)
        {
            step = 50;
        }
        break;
    case 50:
        // bal_max_dz_aktif = 6.0f;
        // itung = 0;
        if (imu_yaw >= 90 && imu_yaw <= 255)
        {
            printf("Koreksi arah: Robot berputar ke kanan50\n");
            coba_putar_kanan_tanggav2();
        }
        else if ((imu_yaw >= 281 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 25))
        {
            printf("Koreksi arah: Robot berputar ke kiri50\n");
            coba_putar_kiri_tanggav2();
        }
        else
        {
            printf("Robot sudah dalam heading yang benar, maju rintangan dengan arah tangga50\n");
            tanggav2(); // ini yang di pakai
            // tangga_korban4_balancing_sahdad();
            // tanggav2_balancing();
            // itung++;
        }
        if ((imu_roll >= 245 && imu_roll <= 265) || (imu_roll >= 20 && imu_roll <= 25))
        {
            step = 51;
        }
        // ros::Duration(0.1).sleep(); // Tambahkan jeda 100ms agar robot bisa merespon
        // if (itung > 15)
        // {
        //     step = 44;
        // }
        // else
        // {
        //     step = 43;
        // }
        break;
    case 51:
        // Periksa kondisi yaw untuk koreksi arah terlebih dahulu
        if (imu_yaw >= 90 && imu_yaw <= 255)
        {
            printf("Koreksi arah: Robot berputar ke kanan51\n");
            coba_putar_kanan_tanggav2();
        }
        else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 24))
        {
            printf("Koreksi arah: Robot berputar ke kiri51\n");
            coba_putar_kiri_tanggav2();
        }
        else
        {
            printf("Robot berada dalam heading yang benar, maju rintangan51\n");
            tanggav2(); // ini yang di pakai
            //  tangga_korban4_balancing_sahdad();
            // tangga_korban4_balancing();
        }
        if ((imu_roll >= 230 && imu_roll <= 240) || (imu_roll >= 0 && imu_roll <= 10)) //(imu_roll >= 350 && imu_roll <= 360)
        {
            printf("menuju case 52\n");
            step = 52;
        }
        break;
    case 52:
        //  bal_max_dz_aktif = 22.0f; 
        if (imu_yaw >= 90 && imu_yaw <= 260)
        {
            printf("Koreksi arah: Robot berputar ke kanancase27\n");
            coba_putar_kananv2();
        }
        else if ((imu_yaw >= 280 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase27\n");
            coba_putar_kiriv2();
        }
        else
        {
            // itung = 0;
            coba_maju11();
            printf("Robot sedang melakukan case28\n");
            itung_gerak++;
        }
        // coba_maju11(); //  coba_maju11();// tangga_korban44(); //
        // itung++;
        if (itung_gerak >= 4) // 18
        {
            step = 53;
            printf("case 52 selesai\n");
        }
        else
        {
            step = 52;
        }
        //     break;
        // printf("Koreksi arah: roll robot menuju 25\n");
        // if (Sensor_1 >= 220 && Sensor_1 <= 260) // if (Sensor_1 >= 250 && Sensor_1 <= 270)
        // {
        //     step = 53;
        // }
        break;
    case 53:
        coba_putar_kiriv2();
        if (imu_yaw >= 170 && imu_yaw <= 190)
        {
            if (korban_tergenggam == true)
            {
                setPosisiServoSync(21, 340);
                usleep(500000);
                step = 54;
            }
            else
            {
                printf("[TRANSISI] Korban tidak ada (gagal di case 34). LONCAT ke case 49!\n");
                step = 59;
            }
        }
        break;
    case 54:
        coba_majuv32();
        printf("Korecoba_majuvksi arah: roll robot menuju 55\n");
        if (Sensor_4 > 230 && Sensor_4 < 300) //(Sensor_4 > 300 && Sensor_4 < 330) //
        {
            step = 55;
        }
        break;
    case 55:
        static ros::Time start_time_30;
        setPosisiServoSync(21, 340);
        printf("Robot berada dalam posisi case55\n");

        if (start_time_30.isZero())
            start_time_30 = ros::Time::now();

        // Cek apakah sudah 3 detik
        if ((ros::Time::now() - start_time_30).toSec() >= 0.2)
        {
            step = 56;                    // Pindah ke gerakan berikutnya
            start_time_30 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke56\n");
        }
        break;

        ////////////////////////coba dulu//////////////////////
    case 56:
        static ros::Time start_time_k; // Waktu awal untuk delay
        setPosisiServoSync(19, 800, 20, 170);
        usleep(300000);
        publishServoAngle(3, 40); ///
        usleep(300000);           ////
        publishServoAngle(0, 2);
        usleep(300000);
        printf("Robot berada dalam posisi case56\n");

        if (start_time_k.isZero())
            start_time_k = ros::Time::now();

        if ((ros::Time::now() - start_time_k).toSec() >= 0.2)
        {
            step = 57;                   // Pindah ke gerakan berikutnya
            start_time_k = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke 57\n");
        }
        break;
    case 57:
        static ros::Time start_time_l;
        setPosisiServoSync(19, 350, 20, 320);
        usleep(400000);
        publishServoAngle(0, 30);
        usleep(400000);
        setPosisiServoSync(21, 512);
        printf("Robot berada dalam posisi case57\n");

        if (start_time_l.isZero())
            start_time_l = ros::Time::now();

        if ((ros::Time::now() - start_time_l).toSec() >= 0.2)
        {
            translasi_body_kanan(ultra_slow, 20000);
            step = 58;                   // Pindah ke gerakan berikutnya
            start_time_l = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke 58\n");
        }
        break;
        //////////////////////////////coba dulu///////////////////////////////////////////
    case 58:
        static ros::Time start_time_31; // Waktu awal untuk delay
        publishServoAngle(0, 30);
        usleep(100000);
        setPosisiServoSync(19, 794, 20, 193);
        printf("Robot berada dalam posisi siapcase58\n");

        if (start_time_31.isZero())
            start_time_31 = ros::Time::now();

        if ((ros::Time::now() - start_time_31).toSec() >= 0.1)
        {
            step = 59;
            // step = 23;                  // Pindah ke gerakan berikutnya
            start_time_31 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv3\n");
        }
        printf("Case 58: Robot sedang maju ke 59\n");
        break;
        //////////////////////////////////////// case korban 5 /////////////////////////////////////////////////
    case 59:
        coba_putar_kananv2();
        if (imu_yaw >= 200 && imu_yaw <= 235)
        {
            step = 60;
        }
        break;
    case 60:
        if (centerX == 0)
        {
            putar_kiri_korban();
            printf("Robot diam\n");
        }
        else if (centerX < 340)
        {
            putar_kiri_korban();
            printf("Robot kekiri\n");
        }
        else if (centerX > 460)
        {
            putar_kanan_korban();
            printf("Robot kanan\n");
        }
        else
        {
            maju_korban5();
            printf("Robot maju\n");
            itung_gerak++;
        }
        if (itung_gerak >= 2) // 18
        {
            step = 61;
            printf("itung selesai\n");
        }
        else
        {
            step = 60;
        }
        break;
    case 61:
        static ros::Time start_time_4; // Waktu awal untuk delay
        publishServoAngle(0, 30);
        usleep(100000); // Tunggu sebentar untuk memastikan servo mulai bergerak
        setPosisiServoSync(19, 249, 20, 235);
        printf("Robot berada dalam posisi siapcase22\n");

        // Inisialisasi waktu saat pertama kali masuk case 7
        if (start_time_4.isZero())
            start_time_4 = ros::Time::now();

        // Cek apakah sudah 3 detik
        if ((ros::Time::now() - start_time_4).toSec() >= 0.2)
        {
            step = 62;                   // Pindah ke gerakan berikutnya
            start_time_4 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv3\n");
        }
        printf("Robot sedang melakukan coba_putar_kananv3\n");
        break;
    case 62:
        if (centerX == 0)
        {
            putar_kiri_korban();
            printf("Robot diam\n");
        }
        else if (centerX < 320)
        {
            putar_kiri_korban();
            printf("Robot kekiri\n");
        }
        else if (centerX > 480)
        {
            putar_kanan_korban();
            printf("Robot kanan\n");
        }
        else
        {
            for (int i = 0; i < 8; i++)
            {
                maju_korban5();
            }
            siap_angkat_korban();
            usleep(100000);
            publishServoAngle(0, 3);
            usleep(100000);
            for (int i = 0; i < 2; i++)
            {
                coba_mundurv3();
            }
            printf("Robot ke 63\n");
            step = 63;
        }
        break;
    case 63:
        static ros::Time start_time_21; // Waktu awal untuk delay
        setPosisiServoSync(19, 794, 20, 193);
        printf("Robot berada dalam posisi case63\n");

        // Inisialisasi waktu saat pertama kali masuk case 7
        if (start_time_21.isZero())
            start_time_21 = ros::Time::now();

        // Cek apakah sudah 3 detik
        if ((ros::Time::now() - start_time_21).toSec() >= 0.1)
        {
            step = 64;                    // Pindah ke gerakan berikutnya
            start_time_21 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke 64\n");
        }
        break;
    case 64:
        coba_putar_kiriv2();
        if (imu_yaw >= 160 && imu_yaw <= 200)
        {
            step = 65;
        }
        break;
    case 65:
        if (imu_yaw >= 90 && imu_yaw <= 170)
        {
            printf("Koreksi arah: Robot berputar ke kanancase65\n");
            coba_putar_kanan();
        }
        else if ((imu_yaw >= 190 && imu_yaw <= 360) || (imu_yaw >= 0 && imu_yaw <= 30))
        {
            printf("Koreksi arah: Robot berputar ke kiricase65\n");
            coba_putar_kiri();
        }
        else
        {
            printf("Robot maju rintangan dengan arah luruscase66\n");
            coba_maju3();
            if (Sensor_1 >= 55 && Sensor_1 <= 110)
            {
                step = 66;
            }
        }
        break;
    case 66:
        if (Sensor_3 >= 60 && Sensor_3 <= 265)
        {
            coba_majuv3();
        }
        else if (Sensor_3 >= 275)
        {
            coba_mundurv3();
        }
        else
        {
            step = 67;
        }
        break;
    case 67:
        static ros::Time start_time_35; // Waktu awal untuk delay
        setPosisiServoSync(19, 400, 20, 330);
        printf("Robot berada dalam posisi siapcase67\n");
        // Inisialisasi waktu saat pertama kali masuk case 7
        if (start_time_35.isZero())
            start_time_35 = ros::Time::now();
        // Cek apakah sudah 3 detik
        if ((ros::Time::now() - start_time_35).toSec() >= 0.2)
        {
            step = 68;                    // Pindah ke gerakan berikutnya
            start_time_35 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv3\n");
        }
        printf("Robot sedang melakukan ke 68\n");
        break;
    case 68:
        static ros::Time start_time_41; // Waktu awal untuk delay
        publishServoAngle(0, 30);
        usleep(500000); // Tunggu sebentar untuk memastikan servo mulai bergerak
        translasi_body_kanan(ultra_slow, 30000);
        printf("Robot berada dalam posisi siapcase68\n");

        if (start_time_41.isZero())
            start_time_41 = ros::Time::now();

        // Cek apakah sudah 3 detik
        if ((ros::Time::now() - start_time_41).toSec() >= 0.2)
        {
            step = 69;                    // Pindah ke gerakan berikutnya
            start_time_41 = ros::Time(0); // Reset waktu untuk step berikutnya
            printf("Delay 3 detik selesai, pindah ke coba_putar_kiriv69\n");
        }
        break;
    case 69:
        setPosisiServoSync(19, 794, 20, 193);
        printf("Robot SELESAI\n");
        break;
    default:
        berhenti_robot();
        printf("Robot berhenti\n");
        break;
    }
}
void detectionCallback(const std_msgs::String::ConstPtr &msg)
{
    std::string detection_data = msg->data;
    // Mencari posisi "Korban" dan "Confidence:"
    std::size_t korban_pos = detection_data.find("korban");
    std::size_t at_pos = detection_data.find("(");
    std::size_t comma_pos = detection_data.find(",", at_pos); // Menemukan posisi koma setelah centerX
    std::size_t confidence_pos = detection_data.find("Confidence:");

    if (korban_pos != std::string::npos && at_pos != std::string::npos && comma_pos != std::string::npos && confidence_pos != std::string::npos)
    {
        // Ekstrak centerX
        std::string centerX_str = detection_data.substr(at_pos + 1, confidence_pos - at_pos - 3);        // Mengambil nilai antara "(" dan ","
        std::size_t close_paren_pos = detection_data.find(")", comma_pos);                               // Menemukan posisi tanda ")"
        std::string centerY_str = detection_data.substr(comma_pos + 1, close_paren_pos - comma_pos - 1); // Mengambil nilai antara "," dan ")"
        // Menghapus karakter yang tidak diinginkan seperti tanda kurung atau spasi
        centerY_str.erase(0, centerY_str.find_first_not_of(" \t\n\r()"));        // Hapus karakter yang tidak diinginkan di awal (termasuk tanda kurung)
        centerY_str.erase(centerY_str.find_last_not_of(" \t\n\r()") + 1);        // Hapus karakter yang tidak diinginkan di akhir (termasuk tanda kurung)
        std::string confidence_str = detection_data.substr(confidence_pos + 12); // Mengambil nilai setelah "Confidence: "
        try
        {
            centerX = std::stof(centerX_str); // Mengonversi string ke float
            centerY = std::stof(centerY_str);
            confidence = std::stof(confidence_str); // Mengonversi string ke float
            objek_terdeteksi = true;
            // printf("Center Korban: %.2f, Confidence: %.2f", centerX, confidence);
        }
        catch (const std::exception &e)
        {
            ROS_ERROR("error detection data: %s", e.what());
            objek_terdeteksi = false;
        }
        // printf("Center korban: %.2f, centerY: %.2f, Confidence: %.2f", centerX, centerY, confidence);
    }
    else
    {
        ROS_WARN("Failed to parse detection data.");
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "listener");
    ros::NodeHandle nh;
    // Inisialisasi GPIO untuk tombol
    initGPIO();
    if (!mulai())
    {
        return 1; // Gagal inisialisasi, keluar program
    }
    ros::Subscriber euler_sub = nh.subscribe("imu/euler", 10, imuCallback);
    ros::Subscriber distance_sub = nh.subscribe("sensor_distance", 10, distanceCallback);
    ros::Subscriber sub = nh.subscribe("detections", 1000, detectionCallback);
    ros::Subscriber sub_manual = nh.subscribe("/cmd_manual", 10, manualCommandCallback);
    angle_pub[0] = nh.advertise<std_msgs::Float32>("servo1", 10);
    angle_pub[3] = nh.advertise<std_msgs::Float32>("servo2", 10);
    angle_pub[2] = nh.advertise<std_msgs::Float32>("servo3", 10);
    // 5. WAJIB DAFTARKAN SUBSCRIBER SENSOR IR INI DI DALAM MAIN!
    ros::Subscriber ir_sub = nh.subscribe("sensor_ir", 10, irCallback);
    //ros::Subscriber sub_manual = nh.subscribe("/cmd_manual", 10, manualCommandCallback);
        // IMU dibaca di thread sendiri supaya tetap update saat gerakan kaki memblok
    ros::CallbackQueue imu_queue;
    ros::NodeHandle nh_imu;
    nh_imu.setCallbackQueue(&imu_queue);
    ros::Subscriber imu_f_sub = nh_imu.subscribe("imu/euler_f", 1, imuFCallback);
    ros::AsyncSpinner imu_spinner(1, &imu_queue);
    for (int i = 0; i < 6; i++) foot_raw[i] = NAN;
    ros::Subscriber foot_sub = nh_imu.subscribe("foot_force", 1, footForceCallback);
    
        // fase kaki untuk RViz: 1 = swing, 0 = stance (thread terpisah, tetap jalan saat gait memblok)
    ros::Publisher leg_phase_pub = nh.advertise<std_msgs::Int32MultiArray>("/leg_phase", 1);
    ros::Timer phase_timer = nh_imu.createTimer(ros::Duration(0.02),
        [leg_phase_pub](const ros::TimerEvent &)
        {
            std_msgs::Int32MultiArray m;
            m.data.resize(6);
            for (int i = 0; i < 6; i++) m.data[i] = leg_swing[i] ? 1 : 0;
            leg_phase_pub.publish(m);
        });
    imu_spinner.start();
    ros::Rate loop_rate(33); // Menentukan frekuensi loop (10 Hz)
    while (ros::ok())
    {
        
        updateButtonStatus(); // Perbarui status tombol
        prosesLogika();       // Jalankan logika utama
        // static int pc = 0; if (++pc % 33 == 0) bal_load_params();
        ros::spinOnce();

        loop_rate.sleep();
    }
    GPIO::cleanup();
    return 0;
}