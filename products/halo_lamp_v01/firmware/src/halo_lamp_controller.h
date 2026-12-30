/* HAL-isolated C11 Smart-Lighting Pixel Engine & ABL Safety Core (`halo_lamp_v01`). */
#pragma once

#include "icd_led_map.h"
#include "icd_limits.h"
#include "pf_sil_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

void halo_lamp_init(void);
void halo_lamp_step(const pf_sil_in_t *in, pf_sil_out_t *out);

#ifdef __cplusplus
}
#endif
