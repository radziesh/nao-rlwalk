/* NAO V5 walking controller: observations + network + calm logic + safety. Pure C99, no allocation.
 * The same file on the robot (i686) and in tests (DLL). Weights and constants: policy_weights.h (python -m nao.export).
 * The order of computations is the same as in nao/env.py (tests/test_c.py compares both versions). */
#include <math.h>
#include <string.h>
#include "policy_weights.h"
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

/* raw[46]: gyro[3] rad/s, acc[3] m/s2, board angle XY[2] rad, q[17] rad, |I|[11] A, FSR[8] kg, bumper L, R (after calibration) */
#define NRAW 46
#define DT 0.02f
#define END (QUIET + HOMING)

static float hist[HIST * FRAME], act[NA], cmd[3], q_prev[NA], ang[2], tf[NA], base[NA], phase, sw;
static int fresh = 1, dead, quiet, moved, stopping, wprev, mprev, wt, ct[2];

static float cl(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
static int walking(void) { return fabsf(cmd[0]) + fabsf(cmd[1]) + 0.25f * fabsf(cmd[2]) >= 0.03f; }
static int homing(void) { return !walking() && quiet >= QUIET && quiet < END; }
static int moving(void) { return walking() || homing() || stopping; }

static void dense(const float *W, const float *b, const float *x, float *y, int ni, int no, int elu) {
    for (int i = 0; i < no; i++) {
        const float *w = W + i * ni; float s = b[i];
        for (int j = 0; j < ni; j++) s += w[j] * x[j];
        y[i] = (elu && s < 0.f) ? expf(s) - 1.f : s;
    }
}

static void net1(const float *obs, float *out) {
    static float x[OBS], h1[H1], h2[H2], h3[H3];
    for (int i = 0; i < OBS; i++) x[i] = cl((obs[i] - OBS_MEAN[i]) * OBS_ISTD[i], -8.f, 8.f);
    dense(W0, B0, x, h1, OBS, H1, 1); dense(W1, B1, h1, h2, H1, H2, 1); dense(W2, B2, h2, h3, H2, H3, 1); dense(W3, B3, h3, out, H3, NA, 0);
}

API void nao_net(const float *obs, float *out) {
    net1(obs, out);
#ifdef SYM
    {   /* exactly left/right symmetric: the mean of the policy and of its mirror image (as in training, nao/ppo.py Agent.pi) */
        static float m[OBS], o2[NA]; int i;
        for (i = 0; i < OBS; i++) m[i] = obs[O_IDX[i]] * O_SGN[i];
        net1(m, o2);
        for (i = 0; i < NA; i++) out[i] = .5f * (out[i] + o2[M_IDX[i]] * M_SGN[i]);
    }
#endif
}

static void ankle(float pitch, float *roll, float sg) {
    static const float P[7] = {-1.189442f, -.840027f, -.700051f, -.449946f, .100007f, .349938f, .922755f};
    static const float L[7] = {-.049916f, -.179943f, -.397935f, -.397935f, -.397935f, -.397935f, 0.f}, H[7] = {.075049f, .169995f, .220086f, .768992f, .768992f, .550477f, .049916f};
    int i = 0; float p = cl(pitch, P[0], P[6]), f;
    while (i < 5 && p > P[i + 1]) i++;
    f = (p - P[i]) / (P[i + 1] - P[i]);
    *roll = sg * cl(sg * *roll, L[i] + f * (L[i + 1] - L[i]), H[i] + f * (H[i + 1] - H[i]));
}

/* Joint ranges; limbs do not press on each other; AnkleRoll depends on AnklePitch */
static void limits(float *t) {
    float d, m; int k;
    for (k = 0; k < NA; k++) t[k] = cl(t[k], Q_LO[k], Q_HI[k]);
    d = LEG_GAP - (t[1] - t[6]); if (d > 0.f) { t[1] += .5f * d; t[6] -= .5f * d; }
    m = ARM_GAP + (t[1] > 0.f ? t[1] : 0.f); if (t[12] < m) t[12] = m;
    m = -ARM_GAP + (t[6] < 0.f ? t[6] : 0.f); if (t[15] > m) t[15] = m;
    ankle(t[4], &t[5], 1.f); ankle(t[9], &t[10], -1.f);
}

static void symmetrize(const float *t, float *o) {
    float d; int k;
    for (k = 0; k < NA; k++) o[k] = .5f * (t[k] + t[M_IDX[k]] * M_SGN[k]);
    d = HYP_STAND - o[0]; o[0] = HYP_STAND; o[2] -= .7071f * d; o[7] -= .7071f * d;
    o[5] = -o[1] + .01f; o[10] = -o[6] - .01f;      /* soles flat (rlwalk_log_push9_2: averaged poses stood on the inner edges) */
}

static int feet_off(const float *q) {
    float l = .1f * sinf(q[2]) + .1029f * sinf(q[2] + q[3]), r = .1f * sinf(q[7]) + .1029f * sinf(q[7] + q[8]);
    return fabsf(l - r) > .02f || fabsf(q[1] - q[6]) > .10f;
}

/* Unrecoverable fall: tilt > 50 deg, or > 25 deg and going to exceed 60 deg within 0.1 s. May be called every 10 ms.
   In 768 simulated pushes no robot that saved itself tilted by more than 24 deg (tests/test_fall_margin.py). */
API int nao_fallen(const float *raw) {
    for (int i = 0; i < 2; i++) {
        float a = raw[6 + i], w = raw[i];
        if (fabsf(a) > .873f || (fabsf(a) > .436f && a * w > 0.f && fabsf(a + .1f * w) > 1.047f)) return 1;
    }
    return 0;
}

API void nao_reset(void) {
    memset(act, 0, sizeof act); memset(cmd, 0, sizeof cmd); phase = sw = 0.f;
    fresh = 1; dead = quiet = moved = stopping = wprev = mprev = wt = 0; ct[0] = ct[1] = 1;
}
/* step-rate increase over GAIT_HZ (as NaoEnv.gait_rate): GAIT_SIDE >= 0 the larger of forward and side; < 0 slower side steps */
static float gait_rate(void) { float x = cl(cmd[0] / .06f, 0.f, 1.f), y = fminf(fabsf(cmd[1]) / .06f, 1.f);
    return GAIT_SIDE >= 0 ? fmaxf(GAIT_FWD * x, GAIT_SIDE * y) : GAIT_FWD * x + GAIT_SIDE * y * (1 - x); }


static void logic(const float *f, const float *goal) {
    float w = fmaxf(fabsf(f[0]), fabsf(f[1])) / S_GYRO, a = fmaxf(fabsf(f[6]), fabsf(f[7])), q[NA]; int k, wk, ho, dis, qn, mv;
    for (k = 0; k < NA; k++) q[k] = f[8 + k] + Q0[k];
    for (k = 0; k < 3; k++) cmd[k] += cl(cl(goal[k], CMD_LO[k], CMD_HI[k]) - cmd[k], -CMD_SLEW[k], CMD_SLEW[k]);
    wk = walking(); ho = homing();
    stopping = !wk && !ho && (stopping || wprev) && fmodf(phase, .5f) < .42f; wprev = wk;
    dis = w > (ho ? 1.5f : Q_W) || a > (ho ? .40f : Q_A) || wk || stopping;
    if (wk || (dis && (w > 1.f || a > Q_A))) moved = 1;
    qn = dis ? 0 : (quiet + 1 > END ? END : quiet + 1);
    quiet = qn == QUIET ? ((feet_off(q) && moved) ? QUIET - 1 : END) : qn;      /* feet displaced: the policy keeps standing, no homing steps */
    if (quiet == END) moved = 0;
    sw = cl(quiet == END ? sw + 1.f / SW_UP : sw - 1.f / SW_DOWN, 0.f, 1.f);
    mv = moving();
    if (mv && !mprev && wk && (fabsf(cmd[2]) > .05f || fabsf(cmd[1]) > .01f)) phase = (fabsf(cmd[2]) > .05f ? cmd[2] : cmd[1]) < 0.f ? .5f : 0.f;     /* turning / side step: first the leg on that side */
    mprev = mv; wt = mv ? wt + 1 : 0;
    if (mv) phase = fmodf(phase + DT * (homing() ? .5f : (GAIT_HZ + gait_rate()) * fminf(.5f + .5f * wt / RAMP, 1.f)), 1.f);     /* first steps: the clock speeds up from half rate */
}

/* Every 20 ms. goal: commanded (vx, vy, wz). Returns 0 = ok, 1 = fall, 2 = bad data; then keeps returning it until nao_reset(). */
API int nao_step(const float *raw, const float *goal, float *target) {
    float f[FRAME]; const float *q = raw + 8; int i, k, mv;
    if (dead) return dead;
    for (i = 0; i < NRAW; i++) if (!(raw[i] > -1e4f && raw[i] < 1e4f)) return dead = 2;
    if (nao_fallen(raw)) return dead = 1;
    if (fresh) for (k = 0; k < NA; k++) { act[k] = 0.f; q_prev[k] = q[k]; tf[k] = base[k] = Q0[k]; }

    for (k = 0; k < 3; k++) { f[k] = raw[k] * S_GYRO; f[3 + k] = cl(raw[3 + k] / 9.81f, -2.f, 2.f); }
    for (k = 0; k < 2; k++) {                 /* the board angle mixes in acceleration: in the short term we trust the gyroscope */
        ang[k] = fresh ? raw[6 + k] : ang[k] + raw[k] * DT;
        ang[k] += (raw[6 + k] - ang[k]) * DT / .5f; f[6 + k] = ang[k];
    }
    for (k = 0; k < NA; k++) { f[8 + k] = q[k] - Q0[k]; f[25 + k] = (q[k] - q_prev[k]) / DT * S_QD; q_prev[k] = q[k]; f[57 + k] = act[k]; }
    for (k = 0; k < 11; k++) f[42 + k] = cl(fabsf(raw[25 + k]), 0.f, 3.f) * S_CUR;
    for (k = 0; k < 2; k++) {                 /* FSR: only foot loaded / hanging */
        float s = 0.f; for (i = 0; i < 4; i++) s += cl(raw[36 + 4 * k + i], 0.f, 5.f);
        ct[k] = s > (ct[k] ? .2f : .4f); f[53 + k] = (float)ct[k]; f[55 + k] = raw[44 + k] > .5f ? 1.f : 0.f;
    }
    mv = moving();
    for (k = 0; k < 3; k++) f[74 + k] = walking() ? cmd[k] * S_CMD[k] : 0.f;
    f[74] *= 1.f - TURN_SLOW * fabsf(cmd[2]) / CMD_HI[2];
    f[77] = mv ? sinf(6.2831853f * phase) : 0.f; f[78] = mv ? cosf(6.2831853f * phase) : 0.f;
    if (fresh) for (i = 0; i < HIST; i++) memcpy(hist + i * FRAME, f, sizeof f);
    else { memmove(hist, hist + FRAME, (HIST - 1) * FRAME * sizeof(float)); memcpy(hist + (HIST - 1) * FRAME, f, sizeof f); }
    fresh = 0;

    nao_net(hist, act); logic(f, goal);
    for (k = 0; k < NA; k++) {
        if (!(act[k] > -1e3f && act[k] < 1e3f)) return dead = 2;
        act[k] = cl(act[k], -4.f, 4.f); target[k] = Q0[k] + A_SCALE[k] * act[k];
    }
    limits(target);
    if (sw <= 0.f) { for (k = 0; k < NA; k++) tf[k] += .05f * (target[k] - tf[k]); symmetrize(tf, base); }
    for (k = 0; k < NA; k++) target[k] += sw * (base[k] - target[k]);
    limits(target);
    return 0;
}

API void nao_default_pose(float *q) { memcpy(q, Q0, sizeof(float) * NA); }
API void nao_debug(float *o) { o[0] = sw; o[1] = (float)quiet; o[2] = phase; o[3] = (float)moving(); }
