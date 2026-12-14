#include "qmsd_rgb_phase.h"

#ifdef ESP_PLATFORM
__attribute__((section(".iram1.qmsd_rgb_phase")))
#endif
bool qmsd_rgb_phase_step(qmsd_rgb_phase_t *state, bool wrong_origin)
{
    if (!wrong_origin) {
        state->_priv.bad = 0;
        return false;
    }

    // Cycle through 1..64, never through aligned. Retry on frames 2, 66, 130, ...
    if (state->_priv.bad == 64) {
        state->_priv.bad = 1;
    } else {
        state->_priv.bad++;
    }
    return state->_priv.bad == 2;
}

bool qmsd_rgb_report_due(qmsd_rgb_report_t *state, uint32_t restart_total,
                         uint64_t now_ms, uint32_t min_interval_ms)
{
    if (restart_total == state->_priv.seen_total) {
        return false;
    }
    // Consume suppressed events too, so an old fault cannot be reported later.
    state->_priv.seen_total = restart_total;
    if (now_ms < state->_priv.next_report_ms) {
        return false;
    }
    state->_priv.next_report_ms = now_ms + min_interval_ms;
    return true;
}
