#pragma once

#include <stdbool.h>
#include <stdint.h>

// Zero-initialize once. Only a correct VSYNC sample confirms recovery.
typedef struct {
    struct {
        uint8_t bad;
    } _priv;
} qmsd_rgb_phase_t;

bool qmsd_rgb_phase_step(qmsd_rgb_phase_t *state, bool wrong_origin);

static inline bool qmsd_rgb_phase_aligned(const qmsd_rgb_phase_t *state)
{
    return state->_priv.bad == 0;
}

// Separate, zero-initialized task state. now_ms is monotonic uptime.
typedef struct {
    struct {
        uint64_t next_report_ms;
        uint32_t seen_total;
    } _priv;
} qmsd_rgb_report_t;

bool qmsd_rgb_report_due(qmsd_rgb_report_t *state, uint32_t restart_total,
                         uint64_t now_ms, uint32_t min_interval_ms);
