#include <cstdint>
#include <cstdio>

#include "chuds/chuds.hpp"
#include "chuds/mcp_transport.hpp"
#include "common/can_health.hpp"
#include "common/can_rx.hpp"
#include "common/interval.hpp"
#include "common/rpm.hpp"
#include "common/rx_log.hpp"
#include "common/status_led.hpp"
#include "config.hpp"
#include "hardware/adc.h"
#include "pico/stdlib.h"

using namespace chuds::teensy;

static_assert(kSteeringAdc >= 26 && kSteeringAdc <= 29);
static_assert(kBrakeAdc >= 26 && kBrakeAdc <= 29);

constexpr std::uint32_t kPublishPeriodMs = 100;

namespace {

std::uint16_t read_adc(unsigned gpio) {
    adc_select_input(gpio - 26);
    return adc_read();
}

}  // namespace

// teensy node: wheel speed, steering, and brake as telemetry
int main() {
    stdio_init_all();
    cev::rpm_init(kRpm1, kRpm2);
    adc_init();
    adc_gpio_init(kSteeringAdc);
    adc_gpio_init(kBrakeAdc);

    chuds::Bus<chuds::Mcp251863Transport> bus{chuds::Mcp251863Transport{kMcpPins}};

    if (!bus.ready()) {
        std::printf("can init failed\n");
    }

    cev::Interval pub{kPublishPeriodMs};
    cev::StatusLed status{kStatusLed};
    cev::Interval can_retry{5000};
    cev::CanHealth can_health;
    cev::RxLog rx_log{kNodeId};

    while (true) {
        if (!bus.ready() && can_retry.due()) {
            std::printf(bus.retry_init() ? "can init ok\n" : "can init failed\n");
            can_retry.next = make_timeout_time_ms(can_retry.period_ms);
        }
        if (bus.ready()) can_health.check(bus);
        for (int i = 0; i < cev::kMaxRxPerPass; ++i) {
            const auto rx = bus.recv();
            if (!rx) {
                break;
            }
            rx_log.log(*rx);
            status.apply_status_blink(*rx, kNodeId);
        }

        status.tick();

        if (pub.due()) {
            const cev::RpmSample rpm = cev::rpm_take();
            bus.send(Telemetry{rpm.ts, rpm.left, rpm.right, read_adc(kSteeringAdc),
                               read_adc(kBrakeAdc)});
        }
    }
}
