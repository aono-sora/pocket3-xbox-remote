// Derived from esp32-xbox-ble (https://github.com/CaptCanadaMan/esp32-xbox-ble),
// MIT License, Copyright (c) 2026 Andrew Horsburgh. Modified for this project.
// See THIRD_PARTY.md.
#pragma once

#include <cstddef>
#include <cstdint>

#include "controller_state.h"

// HID report parser for the Xbox Series X|S Wireless Controller over BLE.
//
// Byte layout (Report ID 0x01) based on `xpadneo`'s reverse-engineered
// docs (https://github.com/atar-axis/xpadneo/blob/master/docs/descriptors/xbxs.md):
//
//   Byte 0-1   : Left  Stick X  uint16 LE  range 0..65534  (HID Usage X)
//   Byte 2-3   : Left  Stick Y  uint16 LE  range 0..65534  (HID Usage Y)
//   Byte 4-5   : Right Stick X  uint16 LE  range 0..65534  (HID Usage Z)
//   Byte 6-7   : Right Stick Y  uint16 LE  range 0..65534  (HID Usage Rz)
//   Byte 8-9   : Left  Trigger  uint16 LE  range 0..1023   (HID Usage Brake)
//   Byte 10-11 : Right Trigger  uint16 LE  range 0..1023   (HID Usage Accelerator)
//   Byte 12    : D-Pad / Hat    4-bit (low nibble) per HID hat-switch
//                  0 = neutral, 1 = N, 2 = NE, 3 = E, 4 = SE,
//                  5 = S, 6 = SW, 7 = W, 8 = NW
//                  Diagonals set both adjacent direction bits in
//                  ControllerState.buttons (e.g. NW → UP + LEFT).
//   Byte 13    : Buttons 1-8    bitfield
//   Byte 14    : Buttons 9-15   bitfield
//   Byte 15    : Record button  bit 0
//
// Byte offsets are encoded in HIDReportLayout so bench-time validation can
// adjust them without rewriting the parser. Firmware revisions and variant
// controllers occasionally shift offsets - keeping this configurable makes
// adapting cheap.

namespace xbox_source {

// A description of an Xbox-family HID input report's byte layout. The
// parser uses this to extract fields without hardcoding offsets in code.
struct HIDReportLayout {
    // Byte offsets within the input report.
    uint8_t left_stick_x_offset;
    uint8_t left_stick_y_offset;
    uint8_t right_stick_x_offset;
    uint8_t right_stick_y_offset;
    uint8_t left_trigger_offset;
    uint8_t right_trigger_offset;
    uint8_t dpad_offset;
    uint8_t buttons_offset;       // first byte of the buttons bitfield
    uint8_t buttons_length;       // typically 2 bytes (the main bitfield)

    // Byte holding the Share / Record button (Series X|S controllers). Its
    // pressed state is bit 0 of this byte. Decoded separately from the main
    // buttons bitfield because it sits in its own report byte past the
    // bitfield - the same special-case treatment as the D-pad hat byte.
    uint8_t record_offset;

    // Stick range. Xbox controllers report 0..65534 (uint16) with center
    // near 32767. Some variants report -32768..32767 (int16) - making the
    // center configurable supports both.
    uint16_t stick_raw_min;        // 0 for Xbox
    uint16_t stick_raw_max;        // 65534 for Xbox
    uint16_t stick_raw_center;     // 32767 for Xbox

    // Trigger raw maximum. 1023 for Xbox (10-bit range stored in 16-bit field).
    uint16_t trigger_raw_max;

    // Maps HID button bit position (0..15, where 0 = bit 0 of buttons_offset)
    // to a ButtonMask value. Indices with mask 0 are unmapped/ignored.
    uint16_t button_bit_to_mask[16];

    // Minimum report length the parser requires. Reports shorter than this
    // are rejected. Set to (max offset + 1) for the strictest interpretation.
    uint8_t  min_report_length;
};

// Canonical Xbox Series X|S layout. Bench-time validation should confirm
// or override this.
extern const HIDReportLayout kXboxSeriesLayout;

// Parse a raw HID input report into a ControllerState. Returns true on
// success. Returns false (without modifying *out) if length is below
// layout.min_report_length - defensive against truncated reports during
// BLE reconnects or malformed packets.
bool parse_report(const uint8_t* report_bytes,
                  size_t length,
                  const HIDReportLayout& layout,
                  ControllerState* out);

}  // namespace xbox_source
