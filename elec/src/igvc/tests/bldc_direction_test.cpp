#include "../bldc_direction.hpp"
#include <cassert>

int main() {
    BldcDirection d(1000);
    // At rest from boot, either direction starts right away.
    auto out = d.update(-0.5f, 5000);
    assert(out.reverse && out.duty == 0.5f);

    // Reversing while running holds zero duty for the whole dwell, then flips.
    out = d.update(0.25f, 6000);
    assert(out.reverse && out.duty == 0.0f);
    out = d.update(0.25f, 6999);
    assert(out.reverse && out.duty == 0.0f);
    out = d.update(0.25f, 7000);
    assert(!out.reverse && out.duty == 0.25f);

    // Same direction never waits; speeds clamp.
    out = d.update(2.0f, 7001);
    assert(!out.reverse && out.duty == 1.0f);

    // A zero command starts the dwell, so a later reverse can flip at once.
    out = d.update(0.0f, 8000);
    assert(!out.reverse && out.duty == 0.0f);
    out = d.update(-1.0f, 9000);
    assert(out.reverse && out.duty == 1.0f);

    // Going back to the old direction mid-dwell cancels the reversal and runs immediately.
    out = d.update(0.3f, 9100);
    assert(out.reverse && out.duty == 0.0f);
    out = d.update(-0.3f, 9200);
    assert(out.reverse && out.duty == 0.3f);

    // Disabling the driver counts as stopped.
    d.stopped(10000);
    out = d.update(0.4f, 10999);
    assert(out.reverse && out.duty == 0.0f);
    out = d.update(0.4f, 11000);
    assert(!out.reverse && out.duty == 0.4f);
}
