#include "autopilot_controller.h"

#include <cstdio>
#include <cstdlib>

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            std::exit(1);                                                      \
        }                                                                      \
    } while (0)

int main() {
    AutopilotController ap;
    CHECK(!ap.enabled());

    /* 1. Disabled by default: passes operator vector with CADA_SRC_OPERATOR */
    AutopilotDecision d0 = ap.step(false, 350, -200, true, true, 500, 640, 800);
    CHECK(d0.source == CADA_SRC_OPERATOR);
    CHECK(d0.throttle_permille == 350);
    CHECK(d0.steer_permille == -200);
    CHECK(!d0.preempted);

    /* 2. Enabled with marker right of center -> steers right with gentle forward approach */
    ap.set_enabled(true);
    AutopilotDecision d1 = ap.step(false, 0, 0, true, true, 480, 640, 800);
    CHECK(d1.source == CADA_SRC_AUTOPILOT);
    CHECK(d1.steer_permille > 200);
    CHECK(d1.throttle_permille > 100 && d1.throttle_permille <= 220);

    /* 3. Obstacle / dock closer than 180 mm (including 0 mm) -> stops safely */
    AutopilotDecision d2 = ap.step(false, 0, 0, true, true, 320, 640, 150);
    CHECK(d2.source == CADA_SRC_AUTOPILOT);
    CHECK(d2.throttle_permille == 0);
    CHECK(d2.steer_permille == 0);

    AutopilotDecision d2z = ap.step(false, 0, 0, true, true, 320, 640, 0);
    CHECK(d2z.throttle_permille == 0);

    /* 4. Disconnected telemetry or lost visual marker -> zero drive */
    AutopilotDecision d3_disc = ap.step(false, 0, 0, false, true, 320, 640, 800);
    CHECK(d3_disc.throttle_permille == 0);

    AutopilotDecision d3 = ap.step(false, 0, 0, true, false, 0, 640, 800);
    CHECK(d3.source == CADA_SRC_AUTOPILOT);
    CHECK(d3.throttle_permille == 0);
    CHECK(d3.steer_permille == 0);

    /* 4b. Visual hazard detected by TensorRT (obstacle or pet) -> immediate stop */
    AutopilotDecision d3h = ap.step(false, 0, 0, true, true, 480, 640, 800, true);
    CHECK(d3h.source == CADA_SRC_AUTOPILOT);
    CHECK(d3h.throttle_permille == 0);
    CHECK(d3h.steer_permille == 0);

    /* 5. Operator override immediately preempts autopilot and switches source to OPERATOR */
    AutopilotDecision d4 = ap.step(true, -400, 150, true, true, 480, 640, 800);
    CHECK(!ap.enabled());
    CHECK(d4.preempted);
    CHECK(d4.source == CADA_SRC_OPERATOR);
    CHECK(d4.throttle_permille == -400);
    CHECK(d4.steer_permille == 150);

    std::printf("PASS: test_autopilot (visual servoing + obstacle stop + operator preemption)\n");
    return 0;
}
