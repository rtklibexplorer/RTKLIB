// RTCM3 MSM encoder: a signal without a carrier phase must not get one.
#include <math.h>
#include <stdio.h>
#include "../../src/rtklib.h"

static int check(int condition, const char *message) {
    if (!condition) fprintf(stderr, "FAIL: %s\n", message);
    return condition;
}

// Encode one GPS L1 C/A observation as MSM7, decode it and return its phase.
static int encode_decode(rtcm_t *enc, rtcm_t *dec, gtime_t time, double P, double L, uint8_t LLI,
                         obsd_t *out) {
    obsd_t *obs = enc->obs.data;
    int ret = 0;

    *obs = (obsd_t){0};
    obs->time = time;
    obs->sat = satno(SYS_GPS, 1);
    obs->rcv = 1;
    obs->code[0] = CODE_L1C;
    obs->P[0] = P;
    obs->L[0] = L;
    obs->LLI[0] = LLI;
    obs->SNR[0] = 45.0f;
    enc->obs.n = 1;
    enc->time = time;
    if (!gen_rtcm3(enc, 1077, 0, 0)) return 0;

    for (int i = 0; i < enc->nbyte; i++) ret = input_rtcm3(dec, enc->buff[i]);
    if (ret != 1 || dec->obs.n != 1) return 0;
    *out = dec->obs.data[0];
    return 1;
}

int main(void) {
    static rtcm_t enc, dec;
    const double lambda = CLIGHT / FREQL1, P = 21000000.0;
    const double ep[] = {2024, 1, 1, 0, 0, 0};
    // The first epoch has a loss of lock, which stores a phase offset. The third has no phase.
    const double L[] = {P / lambda + 1000.0, P / lambda + 1000.0, 0.0, P / lambda + 1000.0};
    const uint8_t LLI[] = {1, 0, 0, 0};
    double phase[4];
    int ok = 1;

    if (!init_rtcm(&enc) || !init_rtcm(&dec)) return 1;
    dec.time = epoch2time(ep);

    for (int i = 0; i < 4; i++) {
        obsd_t obs;
        if (!check(encode_decode(&enc, &dec, timeadd(epoch2time(ep), i), P, L[i], LLI[i], &obs),
                   "observation encoded and decoded"))
            return 1;
        ok &= check(fabs(obs.P[0] - P) < 0.01, "pseudorange kept");
        phase[i] = obs.L[0];
    }
    ok &= check(phase[0] != 0.0 && phase[1] != 0.0, "phase encoded when there is one");
    ok &= check(phase[2] == 0.0, "no phase encoded when there is none");
    ok &= check(phase[3] != 0.0, "phase encoded again after the gap");
    ok &= check(fabs(phase[3] - phase[1]) < 0.01, "phase offset kept across the gap");

    free_rtcm(&enc);
    free_rtcm(&dec);
    if (ok) printf("%s utest: OK\n", __FILE__);
    return !ok;
}
