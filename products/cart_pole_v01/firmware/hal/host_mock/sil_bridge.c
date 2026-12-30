/* Host-compiled SiL ctypes bridge for `cart_pole_v01`. */
#include "cart_pole_controller.h"
#include "telemetry_wire.h"

static cart_pole_state_t g_state;

void sil_init(void) {
    cart_pole_controller_init(&g_state);
}

void sil_step(const cart_pole_inputs_t *in, cart_pole_outputs_t *out) {
    cart_pole_controller_step(&g_state, in, out);
}

size_t sil_encode_telemetry(const wire_telemetry_frame_t *frame, uint8_t *buf, size_t cap) {
    return telemetry_wire_encode_frame(frame, buf, cap);
}

bool sil_decode_command(const uint8_t *buf, size_t len, wire_command_frame_t *out) {
    return telemetry_wire_decode_command(buf, len, out);
}
