// Derived from esp32-xbox-ble (https://github.com/CaptCanadaMan/esp32-xbox-ble),
// MIT License, Copyright (c) 2026 Andrew Horsburgh. Modified for this project.
// See THIRD_PARTY.md.
#include "xbox_hid_parser.h"

namespace xbox_source {

// Canonical Xbox Series X|S BLE HID input report layout per xpadneo's
// reverse-engineered documentation. Bench-time validation should confirm
// these offsets match what the connected controller actually emits - adjust
// here (or supply a different layout struct) if the bench shows different
// bytes changing for known stick / button inputs.
const HIDReportLayout kXboxSeriesLayout = {
    /*left_stick_x_offset =*/  0,
    /*left_stick_y_offset =*/  2,
    /*right_stick_x_offset =*/ 4,
    /*right_stick_y_offset =*/ 6,
    /*left_trigger_offset =*/  8,
    /*right_trigger_offset =*/ 10,
    /*dpad_offset =*/          12,
    /*buttons_offset =*/       13,
    /*buttons_length =*/       2,
    /*record_offset =*/        15,
    /*stick_raw_min =*/        0,
    /*stick_raw_max =*/        65534,
    /*stick_raw_center =*/     32767,
    /*trigger_raw_max =*/      1023,
    /*button_bit_to_mask =*/ {
        // Standard HID gamepad usage mapping per xpadneo. Bench-validate.
        ButtonMask::A,           // bit 0  → button 1
        ButtonMask::B,           // bit 1  → button 2
        0,                       // bit 2  → unmapped (reserved)
        ButtonMask::X,           // bit 3  → button 4
        ButtonMask::Y,           // bit 4  → button 5
        0,                       // bit 5  → unmapped
        ButtonMask::LB,          // bit 6  → button 7
        ButtonMask::RB,          // bit 7  → button 8
        0,                       // bit 8  → unmapped (in byte 14)
        0,                       // bit 9  → unmapped
        ButtonMask::VIEW,        // bit 10 → "Back" / View button
        ButtonMask::MENU,        // bit 11 → Menu / Start
        ButtonMask::XBOX,        // bit 12 → Xbox / Guide
        ButtonMask::L3,          // bit 13 → left stick click
        ButtonMask::R3,          // bit 14 → right stick click
        0,                       // bit 15 → unused
    },
    /*min_report_length =*/    16,
};

namespace {

// Read a little-endian uint16 at the given offset.
inline uint16_t read_le16(const uint8_t* buf, uint8_t offset) {
    return static_cast<uint16_t>(buf[offset]) |
           (static_cast<uint16_t>(buf[offset + 1]) << 8);
}

// Normalize a raw stick value to [-1.0, 1.0] given its raw range and center.
inline float normalize_stick(uint16_t raw, const HIDReportLayout& layout) {
    // Center the value, then divide by half-range.
    const float centered = static_cast<float>(raw) -
                           static_cast<float>(layout.stick_raw_center);
    const float half_range = static_cast<float>(layout.stick_raw_max -
                                                layout.stick_raw_center);
    if (half_range <= 0.0f) {
        return 0.0f;
    }
    float n = centered / half_range;
    if (n >  1.0f) n =  1.0f;
    if (n < -1.0f) n = -1.0f;
    return n;
}

}  // namespace

bool parse_report(const uint8_t* report_bytes, size_t length,
                  const HIDReportLayout& layout, ControllerState* out) {
    if (length < layout.min_report_length) {
        return false;
    }

    out->left_stick_x  = normalize_stick(read_le16(report_bytes, layout.left_stick_x_offset),  layout);
    out->left_stick_y  = normalize_stick(read_le16(report_bytes, layout.left_stick_y_offset),  layout);
    out->right_stick_x = normalize_stick(read_le16(report_bytes, layout.right_stick_x_offset), layout);
    out->right_stick_y = normalize_stick(read_le16(report_bytes, layout.right_stick_y_offset), layout);

    const float trigger_scale = (layout.trigger_raw_max > 0)
                              ? (1.0f / static_cast<float>(layout.trigger_raw_max))
                              : 0.0f;
    float lt = static_cast<float>(read_le16(report_bytes, layout.left_trigger_offset))  * trigger_scale;
    float rt = static_cast<float>(read_le16(report_bytes, layout.right_trigger_offset)) * trigger_scale;
    if (lt > 1.0f) lt = 1.0f;
    if (rt > 1.0f) rt = 1.0f;
    out->left_trigger  = lt;
    out->right_trigger = rt;

    // Decode buttons from the layout's bitfield. The HID bit position
    // 0..(buttons_length*8 - 1) maps via button_bit_to_mask[] to the
    // canonical ButtonMask values exposed to the rest of the firmware.
    uint16_t button_state = 0;
    const uint8_t num_bits = static_cast<uint8_t>(layout.buttons_length * 8);
    for (uint8_t bit = 0; bit < num_bits && bit < 16; ++bit) {
        const uint8_t byte_idx  = layout.buttons_offset + (bit / 8);
        const uint8_t bit_in_byte = bit % 8;
        if (report_bytes[byte_idx] & (1u << bit_in_byte)) {
            button_state |= layout.button_bit_to_mask[bit];
        }
    }

    // Decode D-pad / hat switch. Low nibble of dpad_offset byte holds
    // the standard HID hat value:
    //   0 = neutral, 1 = N, 2 = NE, 3 = E, 4 = SE,
    //   5 = S, 6 = SW, 7 = W, 8 = NW
    // Diagonals fold into both adjacent direction bits so downstream
    // edge detection (rising-edge on DPAD_LEFT, etc.) works whether
    // the user presses straight L or a diagonal containing L.
    const uint8_t dpad = report_bytes[layout.dpad_offset] & 0x0Fu;
    if (dpad == 8u || dpad == 1u || dpad == 2u) button_state |= ButtonMask::DPAD_UP;
    if (dpad == 4u || dpad == 5u || dpad == 6u) button_state |= ButtonMask::DPAD_DOWN;
    if (dpad == 6u || dpad == 7u || dpad == 8u) button_state |= ButtonMask::DPAD_LEFT;
    if (dpad == 2u || dpad == 3u || dpad == 4u) button_state |= ButtonMask::DPAD_RIGHT;

    // Decode the Share / Record button - bit 0 of its own report byte on
    // Series X|S controllers. It sits past the main buttons bitfield, so it
    // is read explicitly rather than through the bitfield loop above. The
    // length guard at the top of this function guarantees the byte exists.
    if (report_bytes[layout.record_offset] & 0x01u) {
        button_state |= ButtonMask::SHARE;
    }

    out->buttons = button_state;

    return true;
}

}  // namespace xbox_source
