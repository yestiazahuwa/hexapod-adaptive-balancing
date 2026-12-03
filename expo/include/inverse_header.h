#ifndef INVERSE_HEADER_H_
#define INVERSE_HEADER_H_


#include <cstdint>
#include <cmath>
#include <atomic>
#include <chrono>
#include "dynamixel_sdk/dynamixel_sdk.h"
// Control table address
#define ADDR_AX_TORQUE_ENABLE 24 //  Control table address AX is different in Dynamixel model
#define ADDR_AX_GOAL_POSITION 30
#define ADDR_AX_GOAL_SPEED 32
#define ADDR_AX_PRESENT_POSITION 36
// #define LEN_AX_GOAL_POSITION 2
// ==================== MX SERIES ====================
// Control table address
#define ADDR_MX_TORQUE_ENABLE 24
#define ADDR_MX_GOAL_POSITION 30
#define ADDR_MX_GOAL_SPEED 32
#define ADDR_MX_PRESENT_POSITION 36
// #define LEN_AX_GOAL_POSITION 2

// Control table address (for MX-28 using Protocol 1.0)
#define ADDR_MX_TORQUE_ENABLE      24
#define ADDR_MX_GOAL_POSITION      30
#define ADDR_MX_GOAL_SPEED         32
#define ADDR_MX_PRESENT_POSITION   36
#define ADDR_MX_MOVING             46

// Data Byte Length
#define LEN_MX_GOAL_POSITION 2 // AX
#define LEN_MX_PRESENT_POSITION 2

// Data Byte Length
#define LEN_AX 2 // AX
#define LEN_AX_PRESENT_POSITION 2

// Protocol version
#define protocol_version 1.0 // See which protocol version is used in the Dynamixel

// Default setting

#define TORQUE_ENABLE 1                 // Value for enabling the torque
#define TORQUE_DISABLE 0                // Value for disabling the torque
#define DXL_MOVING_STATUS_THRESHOLD 10  // Dynamixel moving status threshold
#define ADDR_AX_MOVING 46


#define ESC_ASCII_VALUE 0x1b

#define DEVICE_NAME "/dev/ttyUSB0"
#define BAUDRATE 1000000


#define DXL_ID_1 1
#define DXL_ID_2 2
#define DXL_ID_3 3
// RTengah
#define DXL_ID_4 4
#define DXL_ID_5 5
#define DXL_ID_6 6
// RBelakang
#define DXL_ID_7 7
#define DXL_ID_8 8
#define DXL_ID_9 9
// LDepan
#define DXL_ID_10 10
#define DXL_ID_11 11
#define DXL_ID_12 12
// LTengah
#define DXL_ID_13 13
#define DXL_ID_14 14
#define DXL_ID_15 15
// LBelakang
#define DXL_ID_16 16
#define DXL_ID_17 17
#define DXL_ID_18 18

#define DXL_ID_19 19
#define DXL_ID_20 20
#define DXL_ID_21 21

#define kL1 0
#define kL2 1
#define kL3 2
#define kR1 3
#define kR2 4
#define kR3 5
#define xx -1 // none

int32_t posisi_servo[18]; int32_t speed_servo[18];

uint8_t dxl_idku[21] = {DXL_ID_1, DXL_ID_2, DXL_ID_3,
                        DXL_ID_4, DXL_ID_5, DXL_ID_6,
                        DXL_ID_7, DXL_ID_8, DXL_ID_9,
                        DXL_ID_10, DXL_ID_11, DXL_ID_12,
                        DXL_ID_13, DXL_ID_14, DXL_ID_15,
                        DXL_ID_16, DXL_ID_17, DXL_ID_18,
                        DXL_ID_19, DXL_ID_20, DXL_ID_21};


dynamixel::PortHandler *portHandler = dynamixel::PortHandler::getPortHandler(DEVICE_NAME);
dynamixel::PacketHandler *packetHandler = dynamixel::PacketHandler::getPacketHandler(protocol_version);
int radToServoax(float rads)
{
    float val = rads * (1023.0 / 5.236);
    return (int)val;
}

int radToServomx(float rads)
{
    float val = rads * (4095 / 6.28318530718);
    return (int)val;
}

// uint8_t setPosisiServoSync();
    //   c       f       t
// IK 21.00; 60.00; 71.80;
float c =  21.00;       //28.64
float f =  70.00;       //65.00 // 60.00
float t =  76.80;          //71.80;       // 81.00
float pi = 3.14285714; // 3.14285714;

// panjang link kaki

float x, y, z, px, py, pz;
float theta_c, theta_f, theta_t, kalkulasi;     // sudut dari analisa IK
float theta_c_real, theta_f_real, theta_t_real; // sudut hasil normalisasi servo
float theta_f1, theta_f2, a, x0, x1;            // digunakan pd perhitungann
float sudut;                                    // digunakan untuk body statis
float step_cal = 1;                             // perhitungan step gait

// KONFIGURASI TRAJECTORY
float iterasi = 0.025;   // banyak step 0.1 = 10 ATAU 0.05=20
#define memori_data 50 // jumlah memori per koordinat per kaki
float dly_trj = 10000;  //delay trajektori yg dipakai

bool done = false;
// float hasil_PID;

// speed robot
int ultra_slow = 128;
int slow = 256;
int med = 512;
int med_fast = 640;
int fast = 756;
int ultra_fast = 0;

// variabel data titik trajectory
int jlh_data;
uint16_t posisi;
//BODY
// float sudut; //digunakan untuk body statis
float max_putar = 10; //derajat

//KONFIGURASI GERAK
//gerak langkah
float max_step = 30; //mm

//gerak putar
float e_theta, e_alpha, e_beta; //sudut rotasi
float step_kanan, step_kiri, step_kanan_x, step_kanan_y, step_kiri_x, step_kiri_y ; //langkah kaki
float body_step, body_step_y, body_step_x, jumlah_step, jumlah_step_y, jumlah_step_x, step_gait, step_gait_y, step_gait_x ;
float arah_2;
float arah;
float waktu;

//koordinat IK sebelum (old)
float o_L1_x, o_L1_y, o_L1_z; //kaki L1
float o_L2_x, o_L2_y, o_L2_z; //kaki L2
float o_L3_x, o_L3_y, o_L3_z; //kaki L3

float o_R1_x, o_R1_y, o_R1_z; //kaki R1
float o_R2_x, o_R2_y, o_R2_z; //kaki R2
float o_R3_x, o_R3_y, o_R3_z; //kaki R3

//koordinat IK baru (new)
float n_L1_x, n_L1_y, n_L1_z; //kaki L1
float n_L2_x, n_L2_y, n_L2_z; //kaki L2
float n_L3_x, n_L3_y, n_L3_z; //kaki L3

float n_R1_x, n_R1_y, n_R1_z; //kaki R1
float n_R2_x, n_R2_y, n_R2_z; //kaki R2
float n_R3_x, n_R3_y, n_R3_z; //kaki R3

// R1
float array_px_R1[memori_data];
float array_py_R1[memori_data];
float array_pz_R1[memori_data];
// R2
float array_px_R2[memori_data];
float array_py_R2[memori_data];
float array_pz_R2[memori_data];
// R3
float array_px_R3[memori_data];
float array_py_R3[memori_data];
float array_pz_R3[memori_data];

// L1
float array_px_L1[memori_data];
float array_py_L1[memori_data];
float array_pz_L1[memori_data];
// L2
float array_px_L2[memori_data];
float array_py_L2[memori_data];
float array_pz_L2[memori_data];
// L2
float array_px_L3[memori_data];
float array_py_L3[memori_data];
float array_pz_L3[memori_data];

// variabel koordinat inverse kinematics (current position)
float L1_x, L1_y, L1_z; // kaki L1
float L2_x, L2_y, L2_z; // kaki L2
float L3_x, L3_y, L3_z; // kaki L3
float R1_x, R1_y, R1_z; // kaki R1
float R2_x, R2_y, R2_z; // kaki R2
float R3_x, R3_y, R3_z; // kaki R3

// float sudut; //digunakan untuk body statis
// float step_cal = 1.15; //perhitungan step gait
float titik_puncak_R1 = -30;    float titik_puncak_R2 = -30;    float titik_puncak_R3 = -30;   //titik puncak langkah -50
float titik_puncak_L1 = -30;    float titik_puncak_L2 = -30;    float titik_puncak_L3 = -30;   //titik puncak langkah -50

//float titik_puncak_R1 = -30;    float titik_puncak_R2 = -30;    float titik_puncak_R3 = -30;   //titik puncak langkah -50
//float titik_puncak_L1 = -30;    float titik_puncak_L2 = -30;    float titik_puncak_L3 = -30;   //titik puncak langkah -50
float x_awal, y_awal, z_awal, z_puncak;
float x_akhir, y_akhir, z_akhir;

//offset bodi (mm)
//kaki L1
float offset_L1_x = 36.25;
float offset_L1_y = -62.79;
float offset_L1_z = 0;
//kaki L2
float offset_L2_x = 72.5;
float offset_L2_y = 0;
float offset_L2_z = 0;
//kaki L3
float offset_L3_x = 36.25;
float offset_L3_y = -62.79;
float offset_L3_z = 0;
//kaki R1
float offset_R1_x = 36.25;
float offset_R1_y = -62.79;
float offset_R1_z = 0;
//kaki R2
float offset_R2_x = 72.5;
float offset_R2_y = 0;
float offset_R2_z = 0;
//kaki R3
float offset_R3_x = 36.25;
float offset_R3_y = -62.79;
float offset_R3_z = 0;

//posisi bodi (current position)
float body_x = 0, body_y = 0;

//sudut bodi (current position)
float body_theta = 0, body_alpha = 0, body_beta = 0;

//sudut arah body
float body_arah = 0;

//variabel koordinat kaki thdp bodi (current position)
float body_L1_x, body_L1_y, body_L1_z; //kaki L1
float body_L2_x, body_L2_y, body_L2_z; //kaki L2
float body_L3_x, body_L3_y, body_L3_z; //kaki L3

float body_R1_x, body_R1_y, body_R1_z; //kaki R1
float body_R2_x, body_R2_y, body_R2_z; //kaki R2
float body_R3_x, body_R3_y, body_R3_z; //kaki R2

//variabel koordinat baru, kaki thdp bodi (new)
float n_body_L1_x, n_body_L1_y, n_body_L1_z; //kaki L1
float n_body_L2_x, n_body_L2_y, n_body_L2_z; //kaki L2
float n_body_L3_x, n_body_L3_y, n_body_L3_z; //kaki L3

float n_body_R1_x, n_body_R1_y, n_body_R1_z; //kaki R1
float n_body_R2_x, n_body_R2_y, n_body_R2_z; //kaki R2
float n_body_R3_x, n_body_R3_y, n_body_R3_z; //kaki R3

//sensor hcsr04
float depan_kiri; float belakang_kiri;
float sensor_belakang; float belakang_kanan;
float depan_kanan; float sensor_depan;
float bodi_z_saat_ini = -80.0; 
float step_z = 5.0;
int korban = 0;
uint16_t goal_position;

//PID
unsigned long previousTime = 0;
unsigned long interval = 1; // interval waktu dalam milidetik
//Define Variables we'll be connecting to
float setpoint, error, delta_error, akumulasi_error, P, I, D, nilai_sensor,
      hasil_PID, error_sebelumnya;
float selisih = 30; float selisih1 = -30;
//Specify the links and initial tuning parameters
float Kp = 0.2, Ki = 12, Kd = 0, T = 0.01;

bool robotBergerak = false;

//tof kanan kiri
int Sensor_1, Sensor_2, Sensor_3, Sensor_4;
struct BalStat {
    long n, off, sat, slew_hit;
    double sum_r2, sum_p2, sum_ddz;
    float max_r, max_p, max_dz, max_ir, max_ip;
    double sum_sf; long n_sf, nocontact, n_stance;
    double sum_cop2; long n_cop;                      // BARU: CoP displacement
};
BalStat bal_stat = {};
 
// ================= BALANCING v2 =================
// ---- UJI RESPONS TERBUKA (plant test): abaikan IMU, paksa sudut koreksi tetap ----
//   0 = normal | 1 = roll +4 | 2 = roll -4 | 3 = pitch +4 | 4 = pitch -4   (derajat setara "cmd" PID)
#ifndef BAL_OPENLOOP_TEST
#define BAL_OPENLOOP_TEST  0
#endif
#define BAL_OPENLOOP_DEG   4.0f
#define BAL_LOG_CSV        1      // 1 = tulis /tmp/bal_log.csv (waktu, roll, pitch, dz) untuk grafik paper
#define BAL_AB_MODE        1      // 0 = balancing mati (baseline), 1 = hidup. Dipakai untuk uji A/B
#define BAL_SIGN_ROLL      1.0f   // balik ke -1.0f kalau koreksi roll malah memperburuk
#define BAL_SIGN_PITCH     1.0f   // balik ke -1.0f kalau koreksi pitch malah memperburuk
 
#define BAL_DEADBAND       0.3f   // zona mati (derajat)
#define BAL_IMU_TIMEOUT    0.3    // detik; data IMU lebih tua dari ini = balancing mati
#define BAL_MEAS_FC        1.0f   // Hz, low-pass pada sudut IMU (membuang derau, bukan goyangan gait)
#define BAL_FOLLOW_TAU     3.0f   // detik, referensi lambat untuk mode FOLLOW (ikut kemiringan medan)
#define BAL_I_LEAK         0.05f   // kebocoran integral (1/detik)  [v2.1: dari 0.3]
#define BAL_I_MAX          6.0f   // batas integral (derajat)      [v2.1: dari 8.0]
#define BAL_MAX_DEG_PITCH  20.0f  // batas keluaran PID pitch (derajat)
#define BAL_MAX_DEG_ROLL   12.0f  // batas keluaran PID roll (derajat)
#define BAL_SLEW_MM_S      100.0f  // laju maksimum perubahan dz (mm/detik), BUKAN per update
#define BAL_DZ_TAU         0.05f  // detik, low-pass pada dz sebelum dikirim ke IK
 
enum { BAL_OFF = 0, BAL_LEVEL = 1, BAL_FOLLOW = 2 };
// BAL_LEVEL  : tahan badan rata (setpoint 0 derajat)
// BAL_FOLLOW : setpoint = kemiringan medan yang diestimasi pelan (untuk tanjakan/tangga)
// BAL_OFF    : sumbu itu tidak dikoreksi
 
struct BalProfile { const char *name; float gain; float max_dz; int mode_roll; int mode_pitch; };
//                                  nama     gain  max_dz(mm)  roll       pitch
const BalProfile BAL_P_STAND = {"STAND", 0.5f, 10.0f, BAL_LEVEL, BAL_LEVEL};//const BalProfile BAL_P_STAND = {"STAND", 1.0f, 26.0f, BAL_LEVEL, BAL_LEVEL}; // Dulu: max_dz 22.0f
const BalProfile BAL_P_WALK  = {"WALK" , 0.7f, 12.0f, BAL_LEVEL, BAL_LEVEL};   // jalan di medan datar
// Ubah max_dz dari 10.0f menjadi 16.0f
const BalProfile BAL_P_SLOPE = {"SLOPE", 1.0f, 30.0f, BAL_LEVEL, BAL_LEVEL};//const BalProfile BAL_P_SLOPE = {"SLOPE", 0.7f, 22.0f, BAL_LEVEL, BAL_LEVEL}; 
const BalProfile BAL_P_STAIR = {"STAIR", 0.6f, 6.0f, BAL_FOLLOW, BAL_LEVEL};
const BalProfile BAL_P_ROCK = {"ROCK", 0.7f, 16.0f, BAL_LEVEL, BAL_LEVEL};
std::atomic<float>    bal_roll_deg(0.0f), bal_pitch_deg(0.0f);
std::atomic<double>   bal_last_imu_time(0.0);
std::atomic<uint32_t> bal_imu_seq(0);        // naik 1 tiap sampel IMU baru (diisi di imuFCallback)
std::atomic<bool>     balance_enabled(false);

float bal_dz[6]       = {0, 0, 0, 0, 0, 0};  // koreksi akhir tiap kaki, indeks = kL1,kL2,kL3,kR1,kR2,kR3
float bal_dz_force[6] = {0, 0, 0, 0, 0, 0};  // TAHAP 2: koreksi dari sensor tekanan RFP602 (sekarang 0)
// ================= TAHAP 2: SENSOR TEKANAN RFP602 =================
#define BAL_FORCE_MODE     1     // 0 = hanya baca & catat, 1 = aktif mengoreksi z
#define BAL_FORCE_TIMEOUT  0.3    // detik; data gaya lebih tua dari ini = koreksi gaya mati
#define BAL_FORCE_FC       8.0f   // Hz, low-pass gaya telapak
#define BAL_FORCE_TH       0.15f  // ambang kontak (satuan relatif: 1,0 = beban saat berdiri rata)
#define BAL_KF_MM          2.0f   // mm per 100% deviasi relatif beban (mulai kecil, naikkan bertahap)
#define BAL_DZF_MAX        3.0f   // batas |dz_force| (mm)
#define BAL_DZF_TAU        0.5f  // detik, pelembut koreksi gaya

std::atomic<float>  foot_raw[6];                    // tegangan mentah (V), NaN = gagal baca. Diisi di main()
std::atomic<double> foot_last_time(0.0);
float foot_v0[6] = {0.182f, 0.242f, 0.162f, 0.152f, 0.469f, 0.298f};
float foot_k[6]  = {6.417f, 3.461f, 14.517f, 6.832f, 8.983f, 12.576f};
float foot_F[6]  = {0, 0, 0, 0, 0, 0};              // gaya terfilter
bool  leg_swing[6] = {false, false, false, false, false, false};   // true = kaki sedang fase ayun
/////////////////////////////////////////////////////////////////////////////////////////
// posisi telapak kaki di bodi (mm): L1 L2 L3 R1 R2 R3
const float bal_foot_lat[6] = {81.25f, 162.5f, 81.25f, 81.25f, 162.5f, 81.25f};
const float bal_foot_lon[6] = {140.7f, 0.0f, -140.7f, 140.7f, 0.0f, -140.7f};
const float bal_side[6]     = {+1, +1, +1, -1, -1, -1};   // kiri +, kanan -
 
struct BalAxis { float kp, ki, kd, integ, meas_f, prev_f, ref_slow, cmd; bool first;
                 float err, p_term, d_term; };   // BARU: untuk logging
float dbg_zcmd[6] = {0}, dbg_zcorr[6] = {0};  // z sebelum / sesudah koreksi, per kaki
// LAMA: int   bal_ab_rt = BAL_AB_MODE;
std::atomic<int> bal_ab_rt(BAL_AB_MODE);   // diubah dari thread callback IMU, dibaca thread utama
void  bal_trace_log();
BalAxis ax_roll = {1.2f, 0.15f, 0.0f, 0, 0, 0, 0, 0, true}; // Dulu: {1.2f, 0.15f, 0.05f...}
BalAxis ax_pitch = {1.2f, 0.12f, 0.0f, 0, 0, 0, 0, 0, true}; // Dulu: {1.2f, 0.15f, 0.05f...}
 //BalAxis ax_roll  = {0.7f, 0.02f, 0.15f, 0, 0, 0, 0, 0, true}; // Dulu: {1.2f, 0.15f, 0.05f...}
// BalAxis ax_pitch = {0.7f, 0.02f, 0.15f, 0, 0, 0, 0, 0, true}; // Dulu: {1.2f, 0.15f, 0.05f...}
 // nilai yang bagus untuk slope "rosparam set /bal/ki_roll 0.4"
 // nilai yang bagus untuk datar/walk "rosparam set /bal/ki_roll 0.15f"
inline double bal_now()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
 
void bal_update();
void bal_profile_set(const BalProfile &p);
const BalProfile &bal_profile_for_step(int s);
void inverse_k_balanced(uint8_t dxl_id, float x, float y, float z, int kecepatan);
void bal_stat_reset();
void bal_stat_print(int step_no);
float bal_cop_x = 0, bal_cop_y = 0, bal_cen_x = 0, bal_cen_y = 0;
bool  bal_cop_ok = false;
// =====================================================================
// [1] inverse_header.h  -- tempel di dekat deklarasi fungsi lain
// =====================================================================
#define BAL_STAIR_SWING_FREE  1      // 1 = di profil STAIR, kaki AYUN tidak dikoreksi IMU
#define STAIR_YAW_SP         -90.0f  // yaw (domain -180..180) saat robot lurus menghadap tangga.
                                     // GANTI dengan nilai yang kamu ukur sendiri (270 derajat = -90)
#define STAIR_YAW_BIAS_MAX    6.0f   // mm, batas geser y kaki ayun untuk koreksi arah
 
void trj_langkah_tangga(uint32_t dxl_id, float x0, float y0, float z0,
                        float x1, float y1, float z1_end, float z_clear);
void tanggav3();
void bal_foot_zero(double dur_s);
void bal_foot_tare(double dur_s);
float imu_yaw_global_for_stair = 0.0f;
// 1. Konstanta durasi delay debounce (100 milidetik)
#define BAL_FORCE_DEBOUNCE_MS  100   

// 2. Variable pelacak timestamp waktu awal kaki kehilangan gaya tumpuan
static uint32_t loss_contact_start[6] = {0, 0, 0, 0, 0, 0}; 

// 3. Status kontak kaki yang sudah difilter (dikoreksi dari guncangan sesaat)
static bool foot_contact_stable[6]  = {true, true, true, true, true, true};
bool  leg_swing_f[6] = {false, false, false, false, false, false}; // flag swing tertunda, khusus gaya/CoP
#define BAL_SWING_DELAY 0.15   // detik
// struct BalStat {
//     long n, off, sat, slew_hit;
//     double sum_r2, sum_p2, sum_ddz;
//     float max_r, max_p, max_dz, max_ir, max_ip;
// };
// BalStat bal_stat = {};
// void bal_stat_reset();
// void bal_stat_print(int step_no);
// // extern dynamixel::GroupSyncWrite groupSyncWrite;
// // ================= BALANCING =================
// #define BAL_SIGN_ROLL    1.0f   // balik ke -1.0f kalau arah koreksi roll terbalik
// #define BAL_SIGN_PITCH   1.0f   // balik ke -1.0f kalau arah koreksi pitch terbalik
// #define BAL_MAX_DEG      10.0f  // batas keluaran PID (derajat)
// #define BAL_MAX_DZ       22.0f  // batas koreksi tinggi tiap kaki (mm)
// #define BAL_SLEW         2.0f   // perubahan dz maksimum per langkah trajektori (mm)
// #define BAL_DEADBAND     0.3f   // zona mati (derajat)
// #define BAL_IMU_TIMEOUT  0.3    // detik; data IMU lebih tua dari ini = balancing mati
// #define BAL_I_LEAK   0.3f    // kebocoran integral (1/detik)
// #define BAL_I_MAX    8.0f    // batas integral (derajat)
// #define BAL_MAX_DEG_PITCH  20.0f
// #define BAL_MAX_DEG_ROLL   10.0f
// #define BAL_OPENLOOP_TEST 0

// std::atomic<float>  bal_roll_deg(0.0f), bal_pitch_deg(0.0f);
// std::atomic<double> bal_last_imu_time(0.0);
// std::atomic<bool>   balance_enabled(false);

// float bal_dz[6] = {0, 0, 0, 0, 0, 0};   // indeks = kL1,kL2,kL3,kR1,kR2,kR3
// float bal_gain = 1.0f;
// // posisi pinggul di bodi (mm), heksagon sisi 72.5 (sesuai offset kamu)
// // posisi telapak kaki di bodi (mm): L1 L2 L3 R1 R2 R3
// const float bal_foot_lat[6] = {81.25f, 162.5f, 81.25f, 81.25f, 162.5f, 81.25f};
// const float bal_foot_lon[6] = {140.7f, 0.0f, -140.7f, 140.7f, 0.0f, -140.7f};
// const float bal_side[6]    = {+1, +1, +1, -1, -1, -1};                       // kiri +, kanan -

// struct BalPID { float kp, ki, kd, integ, prev_meas; bool first; };
// BalPID pid_roll  = {0.8f, 0.3f, 0.05f, 0, 0, true};   // ki turun dari 0.5, kd naik sedikit buat redam
// BalPID pid_pitch = {0.8f, 0.3f, 0.05f, 0, 0, true};
// inline double bal_now()
// {
//     return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
// }

// void inverse_k_balanced(uint8_t dxl_id, float x, float y, float z, int kecepatan);
// void bal_update();
// extern float bal_max_dz_aktif;   // deklarasi, nilai default di .cpp

void inverse_k(uint8_t dxl_id, float x, float y, float z, int kecepatan);
void polinomial_trj(uint32_t dxl_id, float xp1, float yp1, float zp1, float xp2, float yp2, float zp2, float xp3, float yp3, float zp3, float xp4, float yp4, float zp4);
void trj_lurus(uint32_t dxl_id, float x0, float y0, float z0, float x1, float y1, float z1);
void trj_langkah(uint32_t dxl_id, float x0, float y0, float z0, float x1, float y1, float zp);
void trj_start(uint32_t id_kakiR1, uint32_t id_kakiR2, uint32_t id_kakiR3, uint32_t id_kakiL1, uint32_t id_kakiL2, uint32_t id_kakiL3, int kecepatan, int dly_trj);
void translasi_body(float pos_x, float pos_y, float pos_z , int kecepatan, int dly_trj);
void siap();
void kirim_semua_servo();
void kalkulasi_PID();
void imupid_jalanbiasa();
void imupid_jalanrintangan();
void coba_majuv2();
void coba_mundurv4();
void mundur_robot();
void coba_putar_kanan_tanggav2();
void coba_putar_kiri_tanggav2();
void inverse_k_with_roll(uint8_t dxl_id, float x, float y, float z, float roll_deg, float offset_y, float offset_z, int kecepatan);
void trj_start_tangga_roll(uint32_t id_kakiR1, uint32_t id_kakiR2, uint32_t id_kakiR3, uint32_t id_kakiL1, uint32_t id_kakiL2, uint32_t id_kakiL3, float roll_deg, float offset_y, int kecepatan, int dly_trj);
void tanggav2_with_roll();
void coba_maju1();
void tanggav2();
void kanan_robot();
void kiri_robot();
void putar_kiri();
void putar_kanan();
void coba_putar_kanan();
void coba_putar_kiri();
void coba_mundur();
void coba_maju2();
void siapv2();
void coba_maju();
void coba_putar_kananv2();
void coba_putar_kiriv2();
void siap_tangga();
void coba_majuv3();
void coba_majuv33();
void tanggav1();
void coba_majurintangan();
void coba_majurintangan1();
void coba_maju3();
void putar_kanan_korban();
void putar_kiri_korban();
void siap_angkat_korban();
void kaki_to_body();
void kaki_to_coxa();
void tangga_korban4();
void salam();
void hormat();
void expo_start_salam_reverse();
void translasi_body_kanan(int kecepatan, int dly_trj);
void hormat();
void trj_start_seimbang(uint32_t id_kakiR1, uint32_t id_kakiR2, uint32_t id_kakiR3, uint32_t id_kakiL1, uint32_t id_kakiL2, uint32_t id_kakiL3, int kecepatan, int dly_trj);
void setPosisiServo(uint8_t dxl_id, uint16_t posisi);
void kalkulasi_pid_keseimbangan();
void setPosisiServoSync(uint8_t dxl_id, uint16_t posisi);
void setPosisiServoSync(uint8_t dxl_id1, uint16_t posisi1, uint8_t dxl_id2, uint16_t posisi2);
// void setPosisiServoSync(std::vector<uint8_t> dxl_ids, std::vector<uint16_t> posisi)

int dxl_comm_result = COMM_TX_FAIL;                                                  // Communication result
bool dxl_addparam_result = false;                                                    // addParam result

uint8_t param_goal_position[2]; uint8_t param_goal_speed[2];


#endif