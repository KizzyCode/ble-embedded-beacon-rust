//! Hardware abstractions shared by the BLE radio roles

use nrf52840_pac::ppi::CH;
use nrf52840_pac::{CLOCK, FICR, PPI, RADIO, TIMER0, TIMER1, TIMER2, TIMER3, TIMER4};

/// Generic factory-programmed device information
#[derive(Debug, Clone, Copy)]
pub struct DeviceInfo {
    /// The device MAC address in display order `[M0, M1, M2, M3, M4, M5]`, with M0 at the left
    mac_address: [u8; 6],
    /// Whether the device MAC address is random
    mac_is_random: bool,
}
impl DeviceInfo {
    /// Reads generic device information from factory registers
    pub fn new(ficr: &FICR) -> Self {
        // FICR words `[0xLLLL_LLLL, 0x0000_HHHH]` become display-order MAC
        // `[M0 = H1, M1 = H0, M2 = L3, M3 = L2, M4 = L1, M5 = L0]`
        let [low, high] = &ficr.deviceaddr;
        let low = low.read().deviceaddr().bits();
        let high = high.read().deviceaddr().bits();
        let mac_address =
            [(high >> 8) as u8, high as u8, (low >> 24) as u8, (low >> 16) as u8, (low >> 8) as u8, low as u8];
        let mac_is_random = ficr.deviceaddrtype.read().deviceaddrtype().is_random();
        Self { mac_address, mac_is_random }
    }

    /// The device MAC address in display order `[M0, M1, M2, M3, M4, M5]`, with M0 at the left
    pub const fn mac_address(&self) -> [u8; 6] {
        self.mac_address
    }

    /// Whether the device MAC address is random
    pub const fn mac_is_random(&self) -> bool {
        self.mac_is_random
    }
}

/// An ownership token proving that the external high-frequency crystal is running
pub struct HfClock {
    _clock: CLOCK,
}
impl HfClock {
    /// Starts the external high-frequency crystal and retains the CLOCK peripheral
    pub fn start(clock: CLOCK) -> Self {
        clock.events_hfclkstarted.reset();
        clock.tasks_hfclkstart.write(|writer| writer.tasks_hfclkstart().set_bit());
        while clock.events_hfclkstarted.read().bits() == 0 {
            core::hint::spin_loop();
        }

        clock.events_hfclkstarted.reset();
        Self { _clock: clock }
    }
}

/// The concrete TIMER peripheral owned by the radio
pub enum RawTimer {
    /// [`TIMER0`]
    Timer0(TIMER0),
    /// [`TIMER1`]
    Timer1(TIMER1),
    /// [`TIMER2`]
    Timer2(TIMER2),
    /// [`TIMER3`]
    Timer3(TIMER3),
    /// [`TIMER4`]
    Timer4(TIMER4),
}
macro_rules! raw_timer_dispatch {
    ($self:expr, |$timer:ident| $operation:expr) => {
        match $self {
            RawTimer::Timer0($timer) => $operation,
            RawTimer::Timer1($timer) => $operation,
            RawTimer::Timer2($timer) => $operation,
            RawTimer::Timer3($timer) => $operation,
            RawTimer::Timer4($timer) => $operation,
        }
    };
}
impl RawTimer {
    /// Configures a stopped timer as a 32-bit counter running at 1 MHz
    pub(crate) fn configure_1mhz(&self) {
        self.stop();
        raw_timer_dispatch!(self, |timer| {
            timer.mode.write(|writer| writer.mode().timer());
            timer.shorts.reset();
            // SAFETY: Prescaler value four divides the timer clock by `2^4`, producing `16 MHz / 16 = 1 MHz`
            timer.prescaler.write(|writer| writer.prescaler().variant(4));
            timer.bitmode.write(|writer| writer.bitmode()._32bit());
        });
        self.reset_compare_event();
        self.reset_compare1_event();
    }

    /// Configures a stopped timer as a 32-bit one-shot running at 1 MHz
    pub(crate) fn configure_oneshot_1mhz(&self) {
        self.configure_1mhz();
        raw_timer_dispatch!(self, |timer| {
            timer.shorts.write(|writer| writer.compare0_clear().enabled().compare0_stop().enabled())
        });
    }

    /// Stops and clears the timer before setting compare zero
    pub(crate) fn prepare(&self, ticks: u32) {
        self.stop();
        raw_timer_dispatch!(self, |timer| timer.tasks_clear.write(|writer| writer.tasks_clear().set_bit()));
        self.set_compare0(ticks);
    }

    /// Sets compare zero without changing the running counter
    pub(crate) fn set_compare0(&self, ticks: u32) {
        self.reset_compare_event();
        raw_timer_dispatch!(self, |timer| {
            // CC[0] stores the complete unsigned range `0x0000_0000..=0xFFFF_FFFF`, so `ticks` maps bit-for-bit
            timer.cc[0].write(|writer| writer.cc().variant(ticks));
        });
    }

    /// Sets compare one without changing the running counter
    pub(crate) fn set_compare1(&self, ticks: u32) {
        self.reset_compare1_event();
        raw_timer_dispatch!(self, |timer| {
            // CC[1] stores the complete unsigned range `0x0000_0000..=0xFFFF_FFFF`, so `ticks` maps bit-for-bit
            timer.cc[1].write(|writer| writer.cc().variant(ticks));
        });
    }

    /// Captures and returns the current counter value
    pub(crate) fn counter(&self) -> u32 {
        raw_timer_dispatch!(self, |timer| {
            timer.tasks_capture[2].write(|writer| writer.tasks_capture().set_bit());
            timer.cc[2].read().cc().bits()
        })
    }

    /// Clears compare event zero
    pub(crate) fn reset_compare_event(&self) {
        raw_timer_dispatch!(self, |timer| { timer.events_compare[0].reset() });
    }

    /// Clears compare event one
    pub(crate) fn reset_compare1_event(&self) {
        raw_timer_dispatch!(self, |timer| { timer.events_compare[1].reset() });
    }

    /// Stops the timer
    pub(crate) fn stop(&self) {
        raw_timer_dispatch!(self, |timer| timer.tasks_stop.write(|writer| writer.tasks_stop().set_bit()));
    }

    /// Removes all timer shortcuts
    pub(crate) fn reset_shortcuts(&self) {
        raw_timer_dispatch!(self, |timer| timer.shorts.reset());
    }
}

/// An owned [`PPI`] peripheral
pub struct Ppi {
    /// The PPI
    ppi: PPI,
}
impl Ppi {
    /// Creates a new owned PPI peripheral
    pub const fn new(ppi: PPI) -> Self {
        Self { ppi }
    }

    /// Takes permanent ownership of the PPI peripheral and returns channel `0` and `1`
    pub fn channels(self) -> (PpiChannel, PpiChannel) {
        unsafe {
            // SAFETY: We exclusively own the PPI at this point, and the channels are non-overlapping
            (PpiChannel::claim(0, self.ppi), PpiChannel::claim(1, (/* self.ppi */)))
        }
    }
}

/// A uniquely owned PPI channel
pub struct PpiChannel {
    channel: usize,
}
impl PpiChannel {
    /// Claims the PPI channel with the given ID
    ///
    /// This funtion is useful if you already have ownership over an individual channel from another source; e.g.
    /// [`Ppi0`](https://docs.rs/nrf52840-hal/0.19.0/nrf52840_hal/ppi/struct.Ppi0.html) from the `nrf52840-hal`-crate.
    ///
    /// # Safety
    /// When using this function, you guarantee that you fully transfer the ownership of the PPI channel for the given
    /// channel id.
    pub unsafe fn claim<T>(channel: usize, _proof_of_ownership: T) -> Self {
        assert!(matches!(channel, 0..=19), "invalid PPI channel index");
        Self { channel }
    }

    /// Enables channel `n` by writing the one-hot mask `1 << n` to `CHENSET` without changing its endpoints
    pub(crate) fn enable(&self) {
        // SAFETY: The construction guarantees that we are the exclusive owners of this PPI channel index
        let register = unsafe { PPI::ptr().as_ref().expect("PPI register pointer is null") };
        // SAFETY: `channel` is in `0..=19`, so the mask sets exactly the defined CHENSET bit belonging to this channel
        register.chenset.write(|writer| unsafe { writer.bits(1 << self.channel) });
    }
    /// Disables channel `n` by writing the one-hot mask `1 << n` to `CHENCLR` without changing its endpoints
    pub(crate) fn disable(&self) {
        // SAFETY: The construction guarantees that we are the exclusive owners of this PPI channel index
        let register = unsafe { PPI::ptr().as_ref().expect("PPI register pointer is null") };
        // SAFETY: `channel` is in `0..=19`, so the mask sets exactly the defined CHENCLR bit belonging to this channel
        register.chenclr.write(|writer| unsafe { writer.bits(1 << self.channel) });
    }

    /// Writes the 32-bit address of `EVENTS_COMPARE[0]` to the channel event endpoint register `EEP`
    pub(crate) fn set_event_timer_compare0(&self, timer: &RawTimer) {
        let endpoint = raw_timer_dispatch!(timer, |timer| { &timer.events_compare[0] as *const _ as u32 });
        self.channel().eep.write(|writer| writer.eep().variant(endpoint));
    }
    /// Writes the 32-bit address of `EVENTS_COMPARE[1]` to the channel event endpoint register `EEP`
    pub(crate) fn set_event_timer_compare1(&self, timer: &RawTimer) {
        let endpoint = raw_timer_dispatch!(timer, |timer| { &timer.events_compare[1] as *const _ as u32 });
        self.channel().eep.write(|writer| writer.eep().variant(endpoint));
    }
    /// Writes the 32-bit address of `TASKS_START` to the channel task endpoint register `TEP`
    pub(crate) fn set_task_timer_start(&self, timer: &RawTimer) {
        let endpoint = raw_timer_dispatch!(timer, |timer| { &timer.tasks_start as *const _ as u32 });
        self.channel().tep.write(|writer| writer.tep().variant(endpoint));
    }

    /// Writes the 32-bit address of RADIO `EVENTS_READY` to the channel event endpoint register `EEP`
    pub(crate) fn set_event_radio_ready(&self, radio: &RADIO) {
        self.channel().eep.write(|writer| writer.eep().variant(&radio.events_ready as *const _ as u32));
    }
    /// Writes the 32-bit address of RADIO `EVENTS_ADDRESS` to the channel event endpoint register `EEP`
    pub(crate) fn set_event_radio_address(&self, radio: &RADIO) {
        self.channel().eep.write(|writer| writer.eep().variant(&radio.events_address as *const _ as u32));
    }
    /// Writes the 32-bit address of RADIO `TASKS_RXEN` to the channel task endpoint register `TEP`
    pub(crate) fn set_task_radio_rxen(&self, radio: &RADIO) {
        self.channel().tep.write(|writer| writer.tep().variant(&radio.tasks_rxen as *const _ as u32));
    }
    /// Writes the 32-bit address of RADIO `TASKS_TXEN` to the channel task endpoint register `TEP`
    pub(crate) fn set_task_radio_txen(&self, radio: &RADIO) {
        self.channel().tep.write(|writer| writer.tep().variant(&radio.tasks_txen as *const _ as u32));
    }
    /// Writes the 32-bit address of RADIO `TASKS_DISABLE` to the channel task endpoint register `TEP`
    pub(crate) fn set_task_radio_disable(&self, radio: &RADIO) {
        self.channel().tep.write(|writer| writer.tep().variant(&radio.tasks_disable as *const _ as u32));
    }

    /// Gets the raw channel peripheral
    #[allow(clippy::indexing_slicing, reason = "index is validated during construction")]
    fn channel(&self) -> &CH {
        // SAFETY: The construction guarantees that we are the exclusive owners of this PPI channel
        let register = unsafe { PPI::ptr().as_ref().expect("PPI register pointer is null") };
        &register.ch[self.channel]
    }
}
