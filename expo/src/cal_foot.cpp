// g++ -std=c++14 cal_foot.cpp -o cal_foot
#include <cstdio>
#include <cmath>
#include "ads1115_foot.h"
static void ambil(FootADC &adc, int N, double m[6], double sd[6])
{
    double s[6] = {0}, s2[6] = {0}; int n[6] = {0};
    for (int k = 0; k < N; k++) {
        float v[6]; adc.read_all(v);
        for (int i = 0; i < 6; i++) if (!std::isnan(v[i])) { s[i] += v[i]; s2[i] += (double)v[i]*v[i]; n[i]++; }
    }
    for (int i = 0; i < 6; i++) {
        m[i]  = n[i] ? s[i]/n[i] : NAN;
        sd[i] = n[i] ? sqrt(fmax(s2[i]/n[i] - m[i]*m[i], 0.0)) : NAN;
    }
}
int main()
{
    FootADC adc; if (!adc.open_bus()) { printf("gagal buka i2c\n"); return 1; }
    const char *nm[6] = {"L1","L2","L3","R1","R2","R3"};
    double v0[6], s0[6], vs[6], ss[6], k[6]; double th = 0;
    printf("1) Angkat robot, SEMUA telapak menggantung, lalu Enter\n"); getchar();
    ambil(adc, 250, v0, s0);
    printf("2) Letakkan robot berdiri diam di lantai datar (pose siap), lalu Enter\n"); getchar();
    ambil(adc, 250, vs, ss);
    printf("\nkaki  V0(V)  sd0(mV)  Vberdiri(V)  k\n");
    for (int i = 0; i < 6; i++) {
        double d = vs[i] - v0[i];
        if (std::isnan(d) || d < 0.02) { printf("%s  BEBAN TERBACA TERLALU KECIL (%.3f V): cek kabel/kanal\n", nm[i], d); k[i] = 1.0; continue; }
        k[i] = 1.0 / d;
        double t = 5.0 * s0[i] * k[i]; if (t > th) th = t;
        printf("%s  %.3f  %.2f  %.3f  %.3f\n", nm[i], v0[i], s0[i]*1000, vs[i], k[i]);
    }
    printf("\nfloat foot_v0[6] = {"); for (int i=0;i<6;i++) printf("%.3ff%s", v0[i], i<5?", ":"};\n");
    printf("float foot_k[6]  = {");  for (int i=0;i<6;i++) printf("%.3ff%s", k[i],  i<5?", ":"};\n");
    printf("BAL_FORCE_TH disarankan >= %.2f\n", th);
}