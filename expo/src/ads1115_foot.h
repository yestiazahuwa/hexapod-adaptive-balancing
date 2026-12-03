#ifndef ADS1115_FOOT_H_
#define ADS1115_FOOT_H_
// Pembaca 6 sensor tekanan RFP602 lewat 2 modul ADS1115 (I2C).
// Dipakai oleh sensor_node (thread foot_force_loop) dan test_foot.cpp.
#include <cstdint>
#include <cmath>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
 
// Pemetaan indeks kaki -> (alamat ADS1115, kanal).
// URUTAN INDEKS HARUS SAMA DENGAN kL1,kL2,kL3,kR1,kR2,kR3 (0..5) di program gait.
// >>> UBAH sesuai kabel aslimu. Cek dengan test_foot: tekan satu telapak, lihat kolom mana yang naik.
struct FootChan { uint8_t addr; int ch; };
static const FootChan FOOT_MAP[6] = {
    {0x48, 2},  // indeks 0 = L1
    {0x48, 1},  // indeks 1 = L2
    {0x48, 0},  // indeks 2 = L3
    {0x49, 1},  // indeks 3 = R1   (hasil uji tekan telapak)
    {0x49, 0},  // indeks 4 = R2
    {0x48, 3},  // indeks 5 = R3
};
 
class FootADC
{
public:
    FootADC() : fd_(-1), glitches_(0) { for (int i = 0; i < 6; i++) { hn_[i] = 0; h_[i][0] = h_[i][1] = h_[i][2] = 0.0f; } }
    ~FootADC() { if (fd_ >= 0) close(fd_); }
 
    bool open_bus(const char *dev = "/dev/i2c-1")
    {
        fd_ = open(dev, O_RDWR);
        return fd_ >= 0;
    }
 
    // Satu kanal, single-shot, +/-4.096 V, 860 SPS. false bila I2C gagal / konversi tidak selesai.
    bool read_volt(uint8_t addr, int ch, float &volt)
    {
        if (fd_ < 0 || ch < 0 || ch > 3) return false;
        if (ioctl(fd_, I2C_SLAVE, addr) < 0) return false;
 
        uint8_t cfg[3] = {0x01, (uint8_t)(0xC3 | (ch << 4)), 0xE3};   // OS=1, MUX=AINch/GND, PGA=4.096V, 860SPS
        if (write(fd_, cfg, 3) != 3) return false;
 
        bool ready = false;
        for (int t = 0; t < 6 && !ready; t++)                          // tunggu bit OS = 1 (konversi selesai)
        {
            usleep(t == 0 ? 1300 : 400);
            uint8_t r1 = 0x01, c[2];
            if (write(fd_, &r1, 1) != 1 || read(fd_, c, 2) != 2) return false;
            ready = (c[0] & 0x80) != 0;
        }
        if (!ready) return false;
 
        uint8_t r0 = 0x00, d[2];
        if (write(fd_, &r0, 1) != 1 || read(fd_, d, 2) != 2) return false;
        int16_t raw = (int16_t)((d[0] << 8) | d[1]);
        if (raw < 0) raw = 0;
        volt = raw * 0.000125f;                                        // LSB = 125 uV pada +/-4.096 V
        return true;
    }
 
    // Satu kanal dengan DUA konversi: konversi pertama dibuang.
    // ADS1115 memakai satu ADC untuk 4 kanal; sumber FSR + resistor pembagi berimpedansi tinggi sehingga
    // sisa tegangan kanal sebelumnya (yang sedang ditekan) masih "bocor" ke kanal berikutnya pada konversi pertama.
    // Akibatnya telapak yang TERANGKAT ikut terbaca > 0 bila tetangganya menapak. Konversi ke-2 sudah bersih.
    bool read_volt_settled(uint8_t addr, int ch, float &volt)
    {
        float dummy;
        if (!read_volt(addr, ch, dummy)) return false;
        return read_volt(addr, ch, volt);
    }
 
    // Baca keenam kaki. Kanal yang GAGAL diisi NaN (bukan 0), supaya kendali tidak mengira "kaki terangkat".
    // Lonjakan 1 sampel dibuang dengan median-3 (keluaran tertunda 1 sampel, ~20-30 ms).
    int read_all(float v[6])
    {
        int ok = 0;
        for (int i = 0; i < 6; i++)
        {
            float x;
            if (!read_volt_settled(FOOT_MAP[i].addr, FOOT_MAP[i].ch, x)) { v[i] = NAN; hn_[i] = 0; continue; }
            ok++;
            h_[i][2] = h_[i][1]; h_[i][1] = h_[i][0]; h_[i][0] = x;
            if (hn_[i] < 3) hn_[i]++;
            if (hn_[i] < 3) { v[i] = x; continue; }
            float a = h_[i][0], b = h_[i][1], c = h_[i][2];
            float med = fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
            if (fabsf(b - med) > 0.15f) glitches_++;                    // titik tengah adalah lonjakan
            v[i] = med;
        }
        return ok;
    }
 
    long glitch_count() const { return glitches_; }
 
private:
    int fd_;
    long glitches_;
    int   hn_[6];
    float h_[6][3];
};
 
#endif