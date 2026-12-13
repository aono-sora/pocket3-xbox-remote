// Derived from esp32-xbox-ble (https://github.com/CaptCanadaMan/esp32-xbox-ble),
// MIT License, Copyright (c) 2026 Andrew Horsburgh. Modified for this project.
// See THIRD_PARTY.md.
#pragma once

#include <cstdint>

// The normalized state of an Xbox controller - the output of the HID parser
// and the input to whatever you build on top. One controller, one snapshot.
//
// Sticks are floats in [-1.0, 1.0], centered at 0. Triggers are floats in
// [0.0, 1.0], resting at 0. Buttons are a single bitfield; test it against
// the masks in the ButtonMask namespace below.
//
// This header depends on nothing - not the BLE layer, not the parser, not
// Arduino. You can pass a ControllerState around, store it, or build one by
// hand in a test without pulling in NimBLE.

namespace xbox_source {

struct ControllerState {
    float    left_stick_x   = 0.0f;
    float    left_stick_y   = 0.0f;
    float    right_stick_x  = 0.0f;
    float    right_stick_y  = 0.0f;
    float    left_trigger   = 0.0f;
    float    right_trigger  = 0.0f;
    uint16_t buttons        = 0;
};

// Bit masks for the `buttons` field. These are the canonical button
// identities the parser produces - the HID report's raw bit layout is
// translated into these, so code downstream of the parser never has to
// know a byte offset.
namespace ButtonMask {
    constexpr uint16_t A          = 1u << 0;
    constexpr uint16_t B          = 1u << 1;
    constexpr uint16_t X          = 1u << 2;
    constexpr uint16_t Y          = 1u << 3;
    constexpr uint16_t LB         = 1u << 4;
    constexpr uint16_t RB         = 1u << 5;
    constexpr uint16_t VIEW       = 1u << 6;
    constexpr uint16_t MENU       = 1u << 7;
    constexpr uint16_t XBOX       = 1u << 8;
    constexpr uint16_t L3         = 1u << 9;
    constexpr uint16_t R3         = 1u << 10;
    constexpr uint16_t SHARE      = 1u << 11;
    constexpr uint16_t DPAD_UP    = 1u << 12;
    constexpr uint16_t DPAD_DOWN  = 1u << 13;
    constexpr uint16_t DPAD_LEFT  = 1u << 14;
    constexpr uint16_t DPAD_RIGHT = 1u << 15;
}  // namespace ButtonMask

}  // namespace xbox_source
