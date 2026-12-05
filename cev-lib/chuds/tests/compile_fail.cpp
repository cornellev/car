#include <cstdint>
#include <expected>

#include "chuds/bus.hpp"
#include "chuds/catalog.hpp"
#include "chuds/frame.hpp"
#include "chuds/ids.hpp"
#include "chuds/message.hpp"
#include "chuds/transport.hpp"

// built once per case by tests/CMakeLists.txt
// test_message.cpp covers the WireBody rules, this covers that every entry point enforces them
namespace {
struct Unmarked {
    std::uint16_t a{};
};

// a wire body that is not in AllMessages
struct Marked {
    static constexpr chuds::CanId kId{chuds::Band::Telemetry, 0x10};
    std::uint16_t a{};
};

struct NullTransport {
    static chuds::TxResult send(const chuds::CanFrame& /*f*/) { return {}; }
    static chuds::RxResult recv() { return std::unexpected(chuds::RxError::Empty); }
};

#ifdef BAD_MAKE_MESSAGE
using SendBody = Unmarked;
#else
using SendBody = Marked;
#endif

#ifdef BAD_BODY_AS
using ReceiveBody = Unmarked;
#else
using ReceiveBody = Marked;
#endif

#ifdef BAD_CATALOG_BODY
using CatalogReadBody = Marked;
#else
using CatalogReadBody = chuds::BodyState;
#endif

#ifdef BAD_BUS_SEND
using BusSendBody = Marked;
#else
using BusSendBody = chuds::BodyState;
#endif

#ifdef BAD_NODE_ID
constexpr std::uint8_t kMessage = 16;
#else
constexpr std::uint8_t kMessage = 15;
#endif

[[maybe_unused]] void send_and_receive() {
    static_cast<void>(chuds::make_message(SendBody{}));
    static_cast<void>(chuds::body_as<ReceiveBody>(chuds::Message{}));
    static_cast<void>(chuds::catalog_body<CatalogReadBody>(chuds::Message{}));
    chuds::Bus<NullTransport> bus;
    static_cast<void>(bus.send(BusSendBody{}));
    static_assert(chuds::node_id(chuds::Band::Status, 0x10, kMessage).raw() != 0);
}
}  // namespace
