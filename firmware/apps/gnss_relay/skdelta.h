/* SignalK delta lines (one JSON object per line), $source gnss-relay.imu, SI units. */
#ifndef FW_SKDELTA_H
#define FW_SKDELTA_H
#include <stdbool.h>
#include <stddef.h>

size_t sk_attitude(char *out, size_t cap, float roll, float pitch, float rot_rate);
size_t sk_heading(char *out, size_t cap, bool magnetic, float psi);   /* psi wrapped into 0..2pi */
size_t sk_pressure(char *out, size_t cap, float pascal);
size_t sk_temperature(char *out, size_t cap, float kelvin);
/* the heading from the chain on core 1 (fx_node), $source gnss-relay.compass; deg, any range */
size_t sk_heading_true(char *out, size_t cap, double deg);

#endif
