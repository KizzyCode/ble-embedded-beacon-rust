[![License BSD-2-Clause](https://img.shields.io/badge/License-BSD--2--Clause-blue.svg)](https://opensource.org/licenses/BSD-2-Clause)
[![License MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![AppVeyor CI](https://ci.appveyor.com/api/projects/status/github/KizzyCode/nrf52840-ble-beacon-rust?svg=true)](https://ci.appveyor.com/project/KizzyCode/nrf52840-ble-beacon-rust)
[![docs.rs](https://docs.rs/nrf52840-ble-beacon/badge.svg)](https://docs.rs/nrf52840-ble-beacon)
[![crates.io](https://img.shields.io/crates/v/nrf52840-ble-beacon.svg)](https://crates.io/crates/nrf52840-ble-beacon)
[![Download numbers](https://img.shields.io/crates/d/nrf52840-ble-beacon.svg)](https://crates.io/crates/nrf52840-ble-beacon)
[![dependency status](https://deps.rs/crate/nrf52840-ble-beacon/latest/status.svg)](https://deps.rs/crate/nrf52840-ble-beacon)

# `nrf52840-ble-beacon`
Welcome to `nrf52840-ble-beacon` 🎉

`nrf52840-ble-beacon` is a minimal crate to send and receive BLE beacons by driving the radio peripheral directly and
without utilizing a firmware blob, radio SDK or protocol stack. The default build accesses peripherals directly through
`nrf52840-pac`.


## Here Be Dragons
This crate aims at providing a minimal implementation with simple best-effort interoperability for service-data beacons.
This also means it is _intentionally_ not a full protocol stack, and it _intentionally_ prioritizes simplicity over full
correctness and edge-case considerations.


## Example
```rust,no_run
use nrf52840_ble_beacon::hal::DeviceInfo;
use nrf52840_ble_beacon::tx::TxPacket;
use nrf52840_ble_beacon::{BleBeaconRxRadio, BleBeaconTxRadio, BleRadio};

const SERVICE_UUID: u128 = 0x89535270_64A1_4CC9_A1B5_D990B0ABA07A;

async fn send(radio: &mut BleRadio, device_info: DeviceInfo) {
    let packet = TxPacket::new(0, 1, SERVICE_UUID, b"beacon payload");
    let mut transmitter = BleBeaconTxRadio::new(radio, device_info);

    // Advertise on primary channel 37 and send the payload on secondary channel 0
    transmitter.send(&packet, (37, 0)).await;
}

async fn receive(radio: &mut BleRadio) {
    let mut receiver = BleBeaconRxRadio::new(radio);
    let packet = receiver.receive(37).await;

    if packet.service_uuid() == SERVICE_UUID {
        let payload = packet.payload();
        // Process `payload`, `packet.mac()`, and `packet.mac_is_random()` here
    }
}
```

## TODO
- [ ] Support for Coded PHY
- [ ] Make radio fully IRQ driven with control channels for config and I/O
- [ ] More generic structure to support more beacon formats
