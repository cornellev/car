#pragma once

#include <compare>
#include <cstdint>
#include <utility>

namespace chuds {

// top 3 bits of the id select the band, low 8 bits are the subaddress
// bands are dense and ordered by priority, so the lower id wins arbitration
enum class Band : std::uint8_t {
    Emergency = 0,
    Command   = 1,
    Telemetry = 2,
    Status    = 3,
};

// an 11-bit standard CAN identifier, 0x000-0x7FF
// exposes only its band, subaddress, and arbitration order
class CanId {
    // band is bits 8-10, subaddress is bits 0-7
    static constexpr int kBandShift                = 8;
    static constexpr std::uint16_t kBandMask       = 0x0700;
    static constexpr std::uint16_t kSubaddressMask = 0x00FF;
    static constexpr std::uint16_t kStandardMax    = 0x07FF;
    static_assert((kBandMask | kSubaddressMask) == kStandardMax);

   public:
    CanId() = default;

    // pack a band and subaddress into an id
    constexpr CanId(Band band, std::uint8_t subaddress) {
        const int band_bits = std::to_underlying(band) << kBandShift;

        raw_ = static_cast<std::uint16_t>(band_bits | subaddress);
    }

    // wrap a raw 11-bit value taken off the wire, for transports only
    [[nodiscard]] static constexpr CanId from_raw(std::uint16_t bits) { return CanId(bits); }

    [[nodiscard]] constexpr Band band() const {
        // apply the mask first, then shift down to the low bits
        // the bits may name a reserved band, which callers reject with is_valid
        return static_cast<Band>((raw_ & kBandMask) >> kBandShift);
    }

    [[nodiscard]] constexpr std::uint8_t subaddress() const {
        return static_cast<std::uint8_t>(raw_ & kSubaddressMask);
    }

    // the raw bits, for transports only
    [[nodiscard]] constexpr std::uint16_t raw() const { return raw_; }

    // within the 11-bit standard range
    [[nodiscard]] constexpr bool is_standard() const { return raw_ <= kStandardMax; }

    // numeric order is arbitration priority, the lower id wins
    [[nodiscard]] constexpr std::strong_ordering operator<=>(const CanId&) const = default;

   private:
    // privated to prevent direct usage, because it is not
    // immediately clear this ctor builds directly from bits
    constexpr explicit CanId(std::uint16_t bits) : raw_(bits) {}

    std::uint16_t raw_{};
};

// largest valid 11-bit standard identifier
inline constexpr CanId kMaxStandardId = CanId::from_raw(0x7FF);

// the last id of a band's range
[[nodiscard]] constexpr CanId band_max(Band band) { return {band, 0xFF}; }

// a band value is defined only over the dense range Emergency..Status
[[nodiscard]] constexpr bool is_valid(Band band) { return band <= Band::Status; }

namespace detail {
// not constexpr, so calling it from node_id or broadcast_id fails the build
inline void id_field_out_of_range() {}
}  // namespace detail

// node's message number `message` (0-15) in a band, id 0xBNM for node block 0xN0
[[nodiscard]] consteval CanId node_id(Band band, std::uint8_t node, std::uint8_t message) {
    if ((node & 0x0F) != 0 || node == 0 || message > 0x0F) {
        detail::id_field_out_of_range();
    }
    return {band, static_cast<std::uint8_t>(node | message)};
}

// broadcast command number `message` (0-15), id 0x10M in the Command band's block 0
[[nodiscard]] consteval CanId broadcast_id(std::uint8_t message) {
    if (message > 0x0F) {
        detail::id_field_out_of_range();
    }
    return {Band::Command, message};
}

}  // namespace chuds
