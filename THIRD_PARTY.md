# Third-party notices

## esp32-xbox-ble

https://github.com/CaptCanadaMan/esp32-xbox-ble (commit db064a2)

The files `pocket_remote/xbox_source.*`, `pocket_remote/xbox_hid_parser.*` and
`pocket_remote/controller_state.h` are derived from this library and modified
for this project (shared BLE scanner, D-pad and bumper event queues, connection
parameters). Its license:

```
MIT License

Copyright (c) 2026 Andrew Horsburgh

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## lib-osmo-ble

https://github.com/yigitkonur/lib-osmo-ble — MIT License, Copyright (c) 2026 Yigit Konur.

Used as a reference for the Pocket 3 BLE pairing sequence, the DUML framing and
the pairing identifier. No files are copied.

## Kaze for DJI

https://github.com/brianmerchant/Kaze-for-DJI — MIT License, Copyright (c) 2026 Brian Merchant.

Used as a reference for the Pocket 3 protocol (docs/POCKET3_DUML_PROTOCOL.md)
and the pairing flow. No files are copied.

## NimBLE-Arduino

https://github.com/h2zero/NimBLE-Arduino — Apache License 2.0.

A build dependency (version 2.5.0, unmodified). It is not included in this
repository.
