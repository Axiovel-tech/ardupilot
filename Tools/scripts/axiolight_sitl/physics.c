// D19 identified plant behind ArduPilot's JSON interface (loopback only). Lock-step.
// roll/pitch accel = b*mix - Lv*body velocity + coloured disturbance; first-order actuators; linear body
// drag.
#include <arpa/inet.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#define G 9.80665
static double par(const char *n, double d)
{
    char *e = getenv(n);
    return e ? atof(e) : d;
}
static double gauss(void)
{
    double u = (rand() + 1.) / (RAND_MAX + 2.), v = (rand() + 1.) / (RAND_MAX + 2.);
    return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}
int main(void)
{
    double br = par("BR", 600), bp = par("BP", 580), by = par("BY", 20), bya = par("BYA", 2),
           Lr = par("LVR", 32), Lp = par("LVP", 20), Dx = par("DX", .38), Dy = par("DY", .47),
           Dz = par("DZ", .4);
    double Tm = par("TM", .0183), td = par("TD", 0.), hov = par("HOV", .345), dist = par("DIST", .8),
           fd = par("FD", 2.), expo = par("EXPO", .38);
    const double gain = par("GAIN", 1), sag = par("SAG", 0);
    double voltage = sag ? 7.8 : 12.6, active = 0;
    srand((int)par("SEED", 1));
    // Controller-visible rotor vibration, independent of the disturbance RNG and rigid-body state.
    const double level = par("NOISE", 0), gx = par("GX", 1), gy = par("GY", 1), acc = par("ACC", 1);
    float (*noise)[6] = NULL;
    size_t count = 0;
    uint64_t phase = (uint64_t)par("SEED", 1) * 7919;
    if (level > 0) {
        FILE *fp = fopen("noise.bin", "rb");
        if (!fp || fseek(fp, 0, SEEK_END)) {
            perror("noise");
            return 2;
        }
        long bytes = ftell(fp);
        rewind(fp);
        if (bytes < 2000 * 24 || bytes % 24)
            return 3;
        count = bytes / 24;
        noise = malloc(bytes);
        if (!noise || fread(noise, 24, count, fp) != count)
            return 4;
        fclose(fp);
    }
    double imu[6] = {0};
    FILE *logimu = fopen("imu.csv", "w");
    const int sy[4] = {1, 1, -1, -1};
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a = {0}, c;
    socklen_t cl = sizeof c;
    a.sin_family = AF_INET;
    a.sin_port = htons(9002);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(s, (void *)&a, sizeof a)) {
        perror("bind");
        return 1;
    }
    struct __attribute__((packed)) {
        uint16_t magic, rate;
        uint32_t n;
        uint16_t pwm[16];
    } k;
    double t = 0, p[3] = {0}, v[3] = {0}, q[4] = {1, 0, 0, 0}, w[3] = {0}, m[4] = {0}, dr = 0, dp = 0;
    double buf[64][4];
    int bi = 0;
    uint32_t last = 0;
    memset(buf, 0, sizeof buf);
    FILE *tr = fopen("truth.csv", "w");
    long step = 0;
    if (!tr || !logimu)
        return 6;
    for (;;) {
        ssize_t r = recvfrom(s, &k, sizeof k, 0, (void *)&c, &cl);
        if (r < (ssize_t)sizeof k || k.magic != 18458 || !k.rate)
            continue;
        double dt = 1. / k.rate;
        if (k.n < last || last == 0) {
            t = 0;
            active = 0;
            memset(p, 0, sizeof p);
            memset(v, 0, sizeof v);
            memset(w, 0, sizeof w);
            memset(m, 0, sizeof m);
            memset(buf, 0, sizeof buf);
            q[0] = 1;
            q[1] = q[2] = q[3] = 0;
            dr = dp = 0;
            fprintf(tr, "reset\n");
        }
        int same = (k.n == last && last);
        last = k.n;
        double ax = 0, ay = 0, az = -G;
        double R[3][3];
        if (!same) {
            if (sag) {
                if (p[2] < -0.05 || active > 0) {
                    active += dt;
                }
                voltage = 7.8 - .22 * fmin(1, active / 2) - .43 * fmin(1, active / 90);
            }
            for (int i = 0; i < 4; i++) {
                double u = (k.pwm[i] - 1000.) / 1000.;
                double x = (u - .15) / .8;
                if (x < 0)
                    x = 0;
                if (x > 1)
                    x = 1;
                if (sag) {
                    x *= voltage / 8.4;
                }
                buf[bi][i] = gain * (expo * x * x + (1 - expo) * x);
                if (k.pwm[i] < 1110)
                    buf[bi][i] = 0;
            }
            int lag = (int)(td / dt + .5);
            if (lag < 0 || lag >= 64)
                return 5;
            int j = (bi - lag + 64) % 64;
            double T = 0, Ro = 0, Pi = 0, Ya = 0, Y0 = 0;
            for (int i = 0; i < 4; i++)
                Y0 += sy[i] * m[i] / 2;
            for (int i = 0; i < 4; i++) {
                m[i] += dt / (Tm + dt) * (buf[j][i] - m[i]);
                T += m[i] / 4;
                Ya += sy[i] * m[i] / 2;
            }
            Ro = m[1] - m[0];
            Pi = m[2] -
                 m[3]; // FRAME_TYPE 0 (PLUS): 1 right, 2 left, 3 front, 4 rear; same normalised +-0.5 factors
            bi = (bi + 1) % 64;
            double alpha = dt * 2 * M_PI * fd, sg = dist * sqrt(2 * alpha);
            dr += -alpha * dr + sg * gauss();
            dp += -alpha * dp + sg * gauss();
            {
                double a0 = q[0], b0 = q[1], c0 = q[2], d0 = q[3];
                R[0][0] = 1 - 2 * (c0 * c0 + d0 * d0);
                R[0][1] = 2 * (b0 * c0 - a0 * d0);
                R[0][2] = 2 * (b0 * d0 + a0 * c0);
                R[1][0] = 2 * (b0 * c0 + a0 * d0);
                R[1][1] = 1 - 2 * (b0 * b0 + d0 * d0);
                R[1][2] = 2 * (c0 * d0 - a0 * b0);
                R[2][0] = 2 * (b0 * d0 - a0 * c0);
                R[2][1] = 2 * (c0 * d0 + a0 * b0);
                R[2][2] = 1 - 2 * (b0 * b0 + c0 * c0);
            }
            double vb[3];
            for (int i = 0; i < 3; i++)
                vb[i] = R[0][i] * v[0] + R[1][i] * v[1] + R[2][i] * v[2];
            ax = -Dx * vb[0];
            ay = -Dy * vb[1];
            az = -G * T / hov - Dz * vb[2];
            double ae[3];
            for (int i = 0; i < 3; i++)
                ae[i] = R[i][0] * ax + R[i][1] * ay + R[i][2] * az;
            ae[2] += G;
            int ground = p[2] >= 0 && ae[2] > 0;
            double wd[3] = {br * Ro - Lr * vb[1] + dr, bp * Pi + Lp * vb[0] + dp,
                            by * Ya + bya * (Ya - Y0) / dt - 1.5 * w[2]};
            if (ground) {
                memset(v, 0, sizeof v);
                memset(w, 0, sizeof w);
                p[2] = 0;
                ax = ay = 0;
                az = -G;
                q[1] = q[2] = 0;
                double n = sqrt(q[0] * q[0] + q[3] * q[3]);
                q[0] /= n;
                q[3] /= n;
            } else {
                for (int i = 0; i < 3; i++) {
                    w[i] += wd[i] * dt;
                    v[i] += ae[i] * dt;
                    p[i] += v[i] * dt;
                }
                double h = .5 * dt, e0 = q[0], e1 = q[1], e2 = q[2], e3 = q[3];
                q[0] += h * (-e1 * w[0] - e2 * w[1] - e3 * w[2]);
                q[1] += h * (e0 * w[0] + e2 * w[2] - e3 * w[1]);
                q[2] += h * (e0 * w[1] - e1 * w[2] + e3 * w[0]);
                q[3] += h * (e0 * w[2] + e1 * w[1] - e2 * w[0]);
                double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
                for (int i = 0; i < 4; i++)
                    q[i] /= n;
            }
            t += dt;
            if (++step % 12 == 0)
                fprintf(tr, "%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f\n", t, p[0], p[1], p[2], v[0], v[1], v[2]);
        }
        if (!same) {
            double scale = level * fmin(1, (m[0] + m[1] + m[2] + m[3]) / (4 * hov));
            double body[6] = {w[0], w[1], w[2], ax, ay, az}, gain[6] = {gx, gy, 1, acc, acc, acc};
            size_t index = count ? (phase + (uint64_t)llround(t * 2000)) % count : 0;
            for (int i = 0; i < 6; i++)
                imu[i] = body[i] + (count ? scale * gain[i] * noise[index][i] : 0);
            if (step % 3 == 0)
                fprintf(logimu, "%.7f,%.8f,%.8f,%.8f,%.8f,%.6f,%d\n", t, w[0], w[1], imu[0], imu[1], scale,
                        k.rate);
        }
        char o[700];
        int n = snprintf(o, sizeof o,
                         "\n{\"timestamp\":%.6f,\"imu\":{\"gyro\":[%.8f,%.8f,%.8f],\"accel_body\":[%.6f,%.6f,"
                         "%.6f]},\"position\":[%.6f,%.6f,%.6f],\"quaternion\":[%.9f,%.9f,%.9f,%.9f],"
                         "\"velocity\":[%.6f,%.6f,%.6f],\"battery\":{\"voltage\":%.5f,\"current\":5.0}}\n",
                         t, imu[0], imu[1], imu[2], imu[3], imu[4], imu[5], p[0], p[1], p[2], q[0], q[1],
                         q[2], q[3], v[0], v[1], v[2], voltage);
        sendto(s, o, n, 0, (void *)&c, cl);
    }
}
