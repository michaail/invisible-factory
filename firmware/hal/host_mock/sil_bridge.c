/* Host Mock HAL & C-ABI SiL Bridge (`env:native` -> libpan_tilt_core.so/.dylib)
 * Loaded directly by evals/sil/ via Python ctypes against MuJoCo robot.mjcf.
 */
#include "pan_tilt_controller.h"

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
