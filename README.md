[![License BSD-2-Clause](https://img.shields.io/badge/License-BSD--2--Clause-blue.svg)](https://opensource.org/licenses/BSD-2-Clause)
[![License MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![AppVeyor CI](https://ci.appveyor.com/api/projects/status/github/KizzyCode/nrf52840-ble-beacon-rust?svg=true)](https://ci.appveyor.com/project/KizzyCode/nrf52840-ble-beacon-rust)

# `embedded-ble-beacon`
Welcome to `embedded-ble-beacon` 🎉

`embedded-ble-beacon` provides a set of minimal crates to send and receive BLE beacons. The crates are designed to be
self-contained, and especially to avoid dependencies on firmware blobs, radio SDKs or similar stacks wherever possible.


## Here Be Dragons
These crates aim at providing minimal implementations with simple best-effort interoperability for service-data beacons.
They are _intentionally_ not designed as a full protocol stack, and they _intentionally_ prioritize minimalism and
simplicity over full correctness and edge-case considerations.


## Supported Devices
- [`nRF52840`](./nrf52840/README.md) via `nrf52840-pac`
