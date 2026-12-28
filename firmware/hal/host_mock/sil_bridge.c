/* Host Mock HAL & C-ABI SiL Bridge (`env:native` -> libpan_tilt_core.so/.dylib)
 * Exposes control core + generated zero-heap proto3 wire codec to MuJoCo SiL & Stage 5 tests.
 */
#include "pan_tilt_controller.h"
#include "telemetry_wire.h"

static pan_tilt_controller_t g_ctrl;

void sil_init(void) {
    pan_tilt_init(&g_ctrl);
}

void sil_step(const pan_tilt_inputs_t *in, pan_tilt_outputs_t *out) {
    pan_tilt_step(&g_ctrl, in, out);
}

int32_t sil_get_latched_fault(void) {
    return g_ctrl.latched_fault;
}

size_t sil_encode_telemetry(
    const wire_telemetry_frame_t *frame,
    uint8_t *out_buf,
    size_t out_cap
) {
    return telemetry_wire_encode_frame(frame, out_buf, out_cap);
}

bool sil_decode_command(
    const uint8_t *in_buf,
    size_t in_len,
    wire_command_frame_t *out_cmd
) {
    return telemetry_wire_decode_command(in_buf, in_len, out_cmd);
}
