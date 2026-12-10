#include "skdelta.h"

#include <math.h>
#include <stdio.h>

#define HEAD "{\"updates\":[{\"$source\":\"gnss-relay.imu\",\"values\":["
#define TAIL "]}]}\n"

static size_t done(int n, size_t cap) { return n < 0 || (size_t)n >= cap ? 0 : (size_t)n; }

size_t sk_attitude(char *out, size_t cap, float roll, float pitch, float rot_rate) {
    return done(snprintf(out, cap,
                         HEAD "{\"path\":\"navigation.attitude\",\"value\":{\"roll\":%.5f,\"pitch\":%.5f,\"yaw\":null}},"
                              "{\"path\":\"navigation.rateOfTurn\",\"value\":%.5f}" TAIL,
                         (double)roll, (double)pitch, (double)rot_rate),
                cap);
}

size_t sk_heading(char *out, size_t cap, bool magnetic, float psi) {
    double p = fmod((double)psi, 2 * M_PI);
    if (p < 0) p += 2 * M_PI;
    return done(snprintf(out, cap, HEAD "{\"path\":\"navigation.%s\",\"value\":%.5f}" TAIL,
                         magnetic ? "headingMagnetic" : "headingCompass", p),
                cap);
}

size_t sk_pressure(char *out, size_t cap, float pascal) {
    return done(snprintf(out, cap, HEAD "{\"path\":\"environment.outside.pressure\",\"value\":%.1f}" TAIL, (double)pascal),
                cap);
}

size_t sk_temperature(char *out, size_t cap, float kelvin) {
    return done(snprintf(out, cap, HEAD "{\"path\":\"environment.inside.temperature\",\"value\":%.2f}" TAIL, (double)kelvin),
                cap);
}
