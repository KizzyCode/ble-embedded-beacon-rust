//! A BLE radio to send non-chained BLE beacons

pub use crate::ble::packet::MAX_BEACON_PAYLOAD_LENGTH;
use crate::ble::packet::{AdvExtInd, AuxAdvInd};
use crate::ble::radio::BleRadio;
use crate::hal::DeviceInfo;
use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll};

/// A high-level extended-advertising packet
#[derive(Debug, Clone, Copy)]
pub struct TxPacket {
    /// The advertising set identifier
    set_id: u8,
    /// The advertising data identifier
    data_id: u16,
    /// The UUID identifying the advertised service
    service_uuid: u128,
    /// The Service Data payload
    payload: [u8; MAX_BEACON_PAYLOAD_LENGTH],
    /// The Service Data payload length
    payload_len: u8,
}
impl TxPacket {
    /// Creates a packet carrying Service Data under the given UUID
    ///
    /// # Panics
    /// Panics if an identifier exceeds its BLE field or the payload is larger than [`MAX_BEACON_PAYLOAD_LENGTH`]
    pub fn new(set_id: u8, data_id: u16, service_uuid: u128, payload: &[u8]) -> Self {
        assert!(set_id <= 0x0f, "advertising set identifier exceeds 4 bits");
        assert!(data_id <= 0x0fff, "data identifier exceeds 12 bits");
        assert!(payload.len() <= MAX_BEACON_PAYLOAD_LENGTH, "payload is too large");

        // Copy the application payload while the binary encoder owns the protocol UUID prefix
        let payload_len = payload.len().try_into().expect("payload length must fit in one byte");
        let mut payload_buf = [0; MAX_BEACON_PAYLOAD_LENGTH];
        (payload_buf.get_mut(..payload.len()))
            .expect("validated payload must fit in packet storage")
            .copy_from_slice(payload);

        // Init packet
        Self { set_id, data_id, service_uuid, payload: payload_buf, payload_len }
    }

    /// The Service Data payload without its protocol UUID
    fn payload(&self) -> &[u8] {
        self.payload.get(..self.payload_len as usize).expect("validated payload length must fit in packet storage")
    }
}

/// A radio handler to send non-chained BLE beacons
pub struct BleBeaconTxRadio<'a> {
    /// The BLE radio peripheral
    radio: &'a mut BleRadio,
    /// The device info about us as sender
    device_info: DeviceInfo,
}
impl<'a> BleBeaconTxRadio<'a> {
    /// Creates a persistent BLE beacon transmitter
    pub fn new(radio: &'a mut BleRadio, device_info: DeviceInfo) -> Self {
        Self { radio, device_info }
    }

    /// Sends one non-connectable and non-scannable extended advertising event asynchronously
    ///
    /// # Panics
    /// Panics unless the discovery channel is `37`, `38`, or `39` and the payload channel is between `0` and `36`
    pub fn send<'future>(&'future mut self, packet: &TxPacket, channels: (u8, u8)) -> BleBeaconTxFuture<'future, 'a> {
        /// The advertised payload offset `33 * 30 us = 990 us` from the primary packet start
        const AUX_OFFSET_30US_UNIT_COUNT: u8 = 33;
        /// The `960 us` timer comparison that adds a `40 us` fast ramp-up to start TX near `1000 us`
        const PAYLOAD_TXEN_DELAY_US: u32 = 960;

        // Validate the given channels
        let (discovery_channel, payload_channel) = channels;
        assert!(matches!(payload_channel, 0..=36), "invalid payload channel");
        assert!(matches!(discovery_channel, 37..=39), "invalid discovery channel");

        // Encode both packets before beginning the advertising event
        let payload_packet = AuxAdvInd::new(packet.set_id, packet.data_id, packet.service_uuid, packet.payload());
        let discovery_packet = AdvExtInd::new(
            self.device_info.mac_address(),
            self.device_info.mac_is_random(),
            packet.set_id,
            packet.data_id,
            payload_channel,
            AUX_OFFSET_30US_UNIT_COUNT as u16,
        );

        // Start the radio TX task
        self.radio.start_tx(
            (discovery_packet.into_binary(), payload_packet.into_binary()),
            (discovery_channel, payload_channel),
            PAYLOAD_TXEN_DELAY_US,
        );

        // Return the associated future
        BleBeaconTxFuture { task: self }
    }
}
impl Drop for BleBeaconTxRadio<'_> {
    fn drop(&mut self) {
        self.radio.shutdown();
    }
}

/// A cancellation-safe asynchronous BLE beacon transmission
pub struct BleBeaconTxFuture<'future, 'radio> {
    task: &'future mut BleBeaconTxRadio<'radio>,
}
impl Future for BleBeaconTxFuture<'_, '_> {
    type Output = ();

    fn poll(self: Pin<&mut Self>, context: &mut Context) -> Poll<Self::Output> {
        // See if the radio has emitted an event
        let this = self.get_mut();
        match this.task.radio.poll_event(context) {
            false => Poll::Pending,
            true => Poll::Ready(()),
        }
    }
}
