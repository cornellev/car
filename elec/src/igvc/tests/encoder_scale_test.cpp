#include "../encoder_scale.hpp"
#include <cassert>

int main() {
    // Range wrapping through 4095 -> 0, full-scale ADC.
    constexpr EncoderScale s{.zpos = 2950, .mpos = 2150, .adc_at_zpos = 0, .adc_at_mpos = 4095};
    static_assert(s.span() == 3296);
    assert(s.raw_from_adc(0) == 2950);
    assert(s.raw_from_adc(4095) == 2150);
    assert(s.raw_from_adc(-10) == 2950);    // clamps
    assert(s.raw_from_adc(5000) == 2150);
    // 1146 counts up from zpos crosses 4095 -> 0.
    assert(s.raw_from_adc(1424) == 0);
    assert(s.raw_from_adc(2048) == (2950 + 1648) % 4096);

    // A divider that doesn't reach full scale, and no wrap.
    constexpr EncoderScale d{.zpos = 1000, .mpos = 3000, .adc_at_zpos = 100, .adc_at_mpos = 3100};
    assert(d.raw_from_adc(100) == 1000);
    assert(d.raw_from_adc(1600) == 2000);
    assert(d.raw_from_adc(3100) == 3000);
    assert(d.raw_from_adc(0) == 1000);

    // A divider wired so the reading falls as the angle rises.
    constexpr EncoderScale r{.zpos = 1000, .mpos = 3000, .adc_at_zpos = 4000, .adc_at_mpos = 0};
    assert(r.raw_from_adc(4000) == 1000);
    assert(r.raw_from_adc(0) == 3000);
    assert(r.raw_from_adc(2000) == 2000);
}
