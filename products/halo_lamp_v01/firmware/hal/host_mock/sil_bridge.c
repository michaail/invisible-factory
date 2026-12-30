/* Host-compiled SiL bridge implementing unified `pf_sil_abi.h` + `telemetry_wire.h`. */
#include "halo_lamp_controller.h"
#include "telemetry_wire.h"

void pf_sil_init(void) {
    halo_lamp_init();
}

void pf_sil_step(const pf_sil_in_t *in, pf_sil_out_t *out) {
    halo_lamp_step(in, out);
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
