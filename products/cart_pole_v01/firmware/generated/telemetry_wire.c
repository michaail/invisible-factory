/* AUTO-GENERATED FROM spec/icd.yaml & spec/contracts/telemetry.proto — DO NOT EDIT.
 * Zero-heap proto3 binary wire codec verified bit-for-bit against product telemetry_pb2.py.
 * Product: cart_pole_v01 v0.1.0
 * Source ICD SHA-256: 68efec61055a20ce77b2590d7c59f3aff35f55eab4cabb5d9624ae09b40556d3
 */
#include "telemetry_wire.h"

#include <string.h>

typedef struct {
    uint8_t *buf;
    size_t cap;
    size_t pos;
    bool overflow;
} pb_writer_t;

static void pb_write_byte(pb_writer_t *w, uint8_t b) {
    if (w->pos < w->cap) {
        w->buf[w->pos++] = b;
    } else {
        w->overflow = true;
    }
}

static void pb_write_varint(pb_writer_t *w, uint64_t v) {
    while (v >= 0x80ULL) {
        pb_write_byte(w, (uint8_t)((v & 0x7FULL) | 0x80ULL));
        v >>= 7U;
    }
    pb_write_byte(w, (uint8_t)v);
}

static void pb_write_tag(pb_writer_t *w, uint32_t field_num, uint32_t wire_type) {
    pb_write_varint(w, ((uint64_t)field_num << 3U) | (uint64_t)wire_type);
}

static void pb_write_float(pb_writer_t *w, uint32_t field_num, float fval) {
    if (fval == 0.0f) {
        return;
    }
    uint32_t bits = 0U;
    memcpy(&bits, &fval, sizeof(bits));
    pb_write_tag(w, field_num, 5U);
    for (uint32_t i = 0U; i < 4U; ++i) {
        pb_write_byte(w, (uint8_t)((bits >> (i * 8U)) & 0xFFU));
    }
}

static void pb_write_uint64(pb_writer_t *w, uint32_t field_num, uint64_t val) {
    if (val == 0ULL) {
        return;
    }
    pb_write_tag(w, field_num, 0U);
    pb_write_varint(w, val);
}

static void pb_write_uint32(pb_writer_t *w, uint32_t field_num, uint32_t val) {
    if (val == 0U) {
        return;
    }
    pb_write_tag(w, field_num, 0U);
    pb_write_varint(w, (uint64_t)val);
}

static void pb_write_bool(pb_writer_t *w, uint32_t field_num, bool val) {
    if (!val) {
        return;
    }
    pb_write_tag(w, field_num, 0U);
    pb_write_byte(w, 1U);
}


static void pb_write_channel(
    pb_writer_t *w,
    uint32_t field_num,
    const wire_channel_state_t *ch
) {
    uint8_t sub_buf[48];
    pb_writer_t sub = {sub_buf, sizeof(sub_buf), 0U, false};
    pb_write_float(&sub, 1U, ch->position);
    pb_write_float(&sub, 2U, ch->velocity);
    pb_write_float(&sub, 3U, ch->effort);
    pb_write_float(&sub, 4U, ch->phase_current_a);
    pb_write_uint32(&sub, 5U, ch->encoder_raw_counts);
    if (sub.overflow) {
        w->overflow = true;
        return;
    }
    if (sub.pos == 0U) {
        return;
    }
    pb_write_tag(w, field_num, 2U);
    pb_write_varint(w, (uint64_t)sub.pos);
    for (size_t i = 0U; i < sub.pos; ++i) {
        pb_write_byte(w, sub_buf[i]);
    }
}


size_t telemetry_wire_encode_frame(
    const wire_telemetry_frame_t *frame,
    uint8_t *out_buf,
    size_t out_cap
) {
    if (frame == NULL || out_buf == NULL || out_cap == 0U) {
        return 0U;
    }
    pb_writer_t w = {out_buf, out_cap, 0U, false};
    pb_write_uint64(&w, 1U, frame->timestamp_us);
    pb_write_uint32(&w, 2U, frame->sequence_id);
    pb_write_uint32(&w, 3U, frame->mode);


    pb_write_channel(&w, 4U, &frame->channels[0U]);

    pb_write_channel(&w, 5U, &frame->channels[1U]);


    pb_write_float(&w, 6U, frame->bus_voltage_v);
    pb_write_float(&w, 7U, frame->bus_current_a);
    pb_write_float(&w, 8U, frame->pcb_temp_c);
    pb_write_uint32(&w, 9U, frame->active_fault);
    pb_write_bool(&w, 10U, frame->safety_enabled);
    return w.overflow ? 0U : w.pos;
}

static bool pb_read_varint(const uint8_t *buf, size_t len, size_t *pos, uint64_t *out) {
    uint64_t result = 0ULL;
    uint32_t shift = 0U;
    while (*pos < len && shift < 64U) {
        uint8_t b = buf[(*pos)++];
        result |= ((uint64_t)(b & 0x7FU)) << shift;
        if ((b & 0x80U) == 0U) {
            *out = result;
            return true;
        }
        shift += 7U;
    }
    return false;
}

static bool pb_read_float(const uint8_t *buf, size_t len, size_t *pos, float *out) {
    if (*pos + 4U > len) {
        return false;
    }
    uint32_t bits =
        ((uint32_t)buf[*pos]) |
        ((uint32_t)buf[*pos + 1U] << 8U) |
        ((uint32_t)buf[*pos + 2U] << 16U) |
        ((uint32_t)buf[*pos + 3U] << 24U);
    *pos += 4U;
    memcpy(out, &bits, sizeof(*out));
    return true;
}

bool telemetry_wire_decode_command(
    const uint8_t *in_buf,
    size_t in_len,
    wire_command_frame_t *out_cmd
) {
    if (out_cmd == NULL || (in_len > 0U && in_buf == NULL)) {
        return false;
    }
    memset(out_cmd, 0, sizeof(*out_cmd));
    size_t pos = 0U;
    uint32_t repeated_target_idx = 0U;
    (void)repeated_target_idx;
    while (pos < in_len) {
        uint64_t tag = 0ULL;
        if (!pb_read_varint(in_buf, in_len, &pos, &tag)) {
            return false;
        }
        uint32_t field_num = (uint32_t)(tag >> 3U);
        uint32_t wire_type = (uint32_t)(tag & 0x7U);
        uint64_t v = 0ULL;
        float fv = 0.0f;

        if (wire_type == 0U) {
            if (!pb_read_varint(in_buf, in_len, &pos, &v)) {
                return false;
            }
            if (field_num == 1U) {
                out_cmd->timestamp_us = v;
            } else if (field_num == 2U) {
                out_cmd->sequence_id = (uint32_t)v;
            } else if (field_num == 3U) {
                out_cmd->mode = (uint32_t)v;
            } else if (field_num == 7U) {
                out_cmd->clear_latched_faults = (v != 0ULL);
            } else if (field_num == 8U) {
                out_cmd->heartbeat_ack = (v != 0ULL);
            }
        } else if (wire_type == 5U) {
            if (!pb_read_float(in_buf, in_len, &pos, &fv)) {
                return false;
            }
            if (field_num == 4U && WIRE_CHANNEL_COUNT > 0U) {
                if (WIRE_CHANNEL_COUNT <= 2U) {
                    out_cmd->targets[0U] = fv;
                } else if (repeated_target_idx < WIRE_CHANNEL_COUNT) {
                    out_cmd->targets[repeated_target_idx++] = fv;
                }
            } else if (field_num == 5U && WIRE_CHANNEL_COUNT >= 2U) {
                out_cmd->targets[1U] = fv;
            } else if (field_num == 6U) {
                out_cmd->max_effort_limit = fv;
            }
        } else if (wire_type == 2U) {
            uint64_t skip_len = 0ULL;
            if (!pb_read_varint(in_buf, in_len, &pos, &skip_len) || pos + skip_len > in_len) {
                return false;
            }
            pos += (size_t)skip_len;
        } else if (wire_type == 1U) {
            if (pos + 8U > in_len) {
                return false;
            }
            pos += 8U;
        } else {
            return false;
        }
    }
    return true;
}
