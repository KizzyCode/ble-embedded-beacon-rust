//! A BLE radio to receive non-chained BLE beacons

use crate::ble::packet::{AdvExtInd, AuxAdvInd, MAX_BEACON_PAYLOAD_LENGTH};
use crate::ble::radio::BleRadio;
use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll};

/// An extended-advertising packet decoded from a BLE beacon
#[derive(Debug)]
pub struct RxPacket {
    /// The sender MAC in display order `[M0, M1, M2, M3, M4, M5]`, with M0 at the left
    mac: [u8; 6],
    /// Whether the sender uses a random device address
    mac_is_random: bool,
    /// The advertising set identifier
    set_id: u8,
    /// The advertising data identifier
    data_id: u16,
    /// The UUID identifying the advertised service
    service_uuid: u128,
    /// The beacon payload buffer
    payload: [u8; MAX_BEACON_PAYLOAD_LENGTH],
    /// The beacon payload length
    payload_len: u8,
}
impl RxPacket {
    /// Creates a high-level packet from matching discovery and payload packets
    fn new(adv_ext_ind: AdvExtInd, aux_adv_ind: AuxAdvInd) -> Self {
        let mut payload_buf = [0; MAX_BEACON_PAYLOAD_LENGTH];
        (payload_buf.get_mut(..aux_adv_ind.payload().len()))
            .expect("decoded payload must fit in packet storage")
            .copy_from_slice(aux_adv_ind.payload());

        Self {
            mac: adv_ext_ind.mac(),
            mac_is_random: adv_ext_ind.mac_is_random(),
            set_id: adv_ext_ind.set_id(),
            data_id: adv_ext_ind.data_id(),
            service_uuid: aux_adv_ind.service_uuid(),
            payload: payload_buf,
            payload_len: aux_adv_ind.payload().len().try_into().expect("decoded payload length must fit in u8"),
        }
    }

    /// The advertiser MAC in display order `[M0, M1, M2, M3, M4, M5]`, with M0 at the left
    pub const fn mac(&self) -> [u8; 6] {
        self.mac
    }

    /// Whether the advertiser MAC address is random or allocated
    pub const fn mac_is_random(&self) -> bool {
        self.mac_is_random
    }

    /// The advertising set identifier
    pub const fn set_id(&self) -> u8 {
        self.set_id
    }

    /// The advertising data identifier
    pub const fn data_id(&self) -> u16 {
        self.data_id
    }

    /// The UUID identifying the advertised service
    pub const fn service_uuid(&self) -> u128 {
        self.service_uuid
    }

    /// The decoded Service Data payload without its protocol UUID
    pub fn payload(&self) -> &[u8] {
        self.payload.get(..self.payload_len as usize).expect("validated payload length must fit in packet storage")
    }
}

/// A radio handler to receive non-chained BLE beacons
pub struct BleBeaconRxRadio<'a> {
    radio: &'a mut BleRadio,
}
impl<'a> BleBeaconRxRadio<'a> {
    /// Creates a persistent BLE beacon receiver using the shared radio peripheral
    pub fn new(radio: &'a mut BleRadio) -> Self {
        Self { radio }
    }

    /// Waits for and returns the next complete extended-advertising packet
    ///
    /// # Panics
    /// This function panics if the discovery channel is not `37`, `38` or `39`
    pub fn receive<'future>(&'future mut self, discovery_channel: u8) -> BleBeaconRxFuture<'future, 'a> {
        assert!(matches!(discovery_channel, 37..=39), "invalid discovery channel");

        // Start the radio RX task and return the associated future
        self.radio.start_rx(discovery_channel);
        BleBeaconRxFuture { task: self, discovery_channel }
    }
}
impl Drop for BleBeaconRxRadio<'_> {
    fn drop(&mut self) {
        self.radio.shutdown();
    }
}

/// A cancellation-safe asynchronous BLE beacon reception
pub struct BleBeaconRxFuture<'future, 'radio> {
    /// The RX control task
    task: &'future mut BleBeaconRxRadio<'radio>,
    /// The discovery channel to listen on
    discovery_channel: u8,
}
impl Future for BleBeaconRxFuture<'_, '_> {
    type Output = RxPacket;

    fn poll(self: Pin<&mut Self>, context: &mut Context) -> Poll<Self::Output> {
        // See if the radio has emitted an event
        let this = self.get_mut();
        let true = this.task.radio.poll_event(context) else {
            return Poll::Pending;
        };

        // Consume the RX packets and restart discovery
        let maybe_complete_rx = this.task.radio.complete_rx();
        this.task.radio.start_rx(this.discovery_channel);

        // Try to parse the received packets
        let Some((adv_ext_ind, aux_adv_ind)) = maybe_complete_rx else {
            return Poll::Pending;
        };
        let Some(adv_ext_ind) = AdvExtInd::from_binary(adv_ext_ind) else {
            return Poll::Pending;
        };
        let Some(aux_adv_ind) = AuxAdvInd::from_binary(aux_adv_ind, adv_ext_ind.adi()) else {
            return Poll::Pending;
        };

        // Yield the parsed RX payload
        let packet = RxPacket::new(adv_ext_ind, aux_adv_ind);
        Poll::Ready(packet)
    }
}
