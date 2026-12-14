#include "qmsd_rgb_phase.h"

#include <assert.h>
#include <stdio.h>

static void prove_liveness(qmsd_rgb_phase_t state)
{
    // From any state, a continuous fault gets exactly one attempt per 64 frames.
    unsigned start = state._priv.bad;
    for (unsigned block = 0; block < 2; block++) {
        unsigned attempts = 0;
        for (unsigned i = 1; i <= 64; i++) {
            bool restart = qmsd_rgb_phase_step(&state, true);
            assert(restart == ((start + i) % 64 == 2));
            assert(!qmsd_rgb_phase_aligned(&state));
            attempts += restart;
        }
        assert(attempts == 1);
    }
}

static unsigned prove_phase(void)
{
    enum { STATES = 65 };
    qmsd_rgb_phase_t queue[STATES] = {0};
    bool seen[STATES] = {true};
    unsigned tail = 1;
    for (unsigned head = 0; head < tail; head++) {
        prove_liveness(queue[head]);
        for (unsigned wrong = 0; wrong <= 1; wrong++) {
            qmsd_rgb_phase_t next = queue[head];
            bool restart = qmsd_rgb_phase_step(&next, wrong);
            unsigned bad = next._priv.bad;
            assert(bad < STATES);
            assert(qmsd_rgb_phase_aligned(&next) == !wrong);
            assert(restart == (wrong && queue[head]._priv.bad == 1));
            if (!seen[bad]) {
                seen[bad] = true;
                queue[tail++] = next;
            }
        }
    }
    assert(tail == STATES);
    return tail;
}

static void check_reports(void)
{
    qmsd_rgb_report_t state = {0};
    assert(!qmsd_rgb_report_due(&state, 0, 0, 100));
    assert(qmsd_rgb_report_due(&state, 1, 0, 100));
    assert(!qmsd_rgb_report_due(&state, 3, 99, 100));
    assert(!qmsd_rgb_report_due(&state, 3, 100, 100));
    assert(qmsd_rgb_report_due(&state, 4, 100, 100));
    assert(!qmsd_rgb_report_due(&state, 4, 200, 100));
    assert(qmsd_rgb_report_due(&state, UINT32_MAX, 200, 100));
    assert(!qmsd_rgb_report_due(&state, 0, 201, 100));
    assert(qmsd_rgb_report_due(&state, 1, 300, 100));
}

int main(void)
{
    unsigned states = prove_phase();
    check_reports();
    printf("[PROOF] qmsd_rgb_phase states=%u liveness=ok\n", states);
    return 0;
}
