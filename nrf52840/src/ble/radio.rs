//! The raw radio peripheral configured for BLE beacon transmission and reception

use crate::ble::packet::{AdvExtInd, PendingAuxAdvInd, RawPacket};
use crate::cell::MutexCell;
use crate::hal::{HfClock, PpiChannel, RawTimer};
use core::mem;
use core::sync::atomic::{self, Ordering};
use core::task::{Context, Waker};
use nrf52840_pac::{Interrupt, NVIC, RADIO, interrupt};

/// Permanent EasyDMA storage for pending ADV_EXT_IND packets
static TX_ADV_EXT_IND: MutexCell<RawPacket> = MutexCell::new(RawPacket::empty());
/// Permanent EasyDMA storage for pending AUX_ADV_IND packets
static TX_AUX_ADV_IND: MutexCell<RawPacket> = MutexCell::new(RawPacket::empty());

/// Permanent EasyDMA storage for pending ADV_EXT_IND packets
static RX_ADV_EXT_IND: MutexCell<RawPacket> = MutexCell::new(RawPacket::empty());
/// Permanent EasyDMA storage for pending AUX_ADV_IND packets
static RX_AUX_ADV_IND: MutexCell<RawPacket> = MutexCell::new(RawPacket::empty());

/// Interrupt-to-task handoff for RADIO completion
static RADIO_STATE: MutexCell<Option<RadioState>> = MutexCell::new(None);

/// The deadline-sensitive transition performed by the RADIO interrupt
#[derive(Default)]
#[allow(clippy::large_enum_variant, reason = "stateful state machine")]
enum ScheduledRadioOperation {
    /// No internal transition is pending
    #[default]
    None,
    /// A subsequent AUX_ADV_IND TX operation is scheduled
    TxScheduled { channel: u8, frequency: u8 },
    /// A subsequent AUX_ADV_IND RX operation is expected
    RxScheduled,
}

/// Shared peripheral and asynchronous state accessed by `BleRadio` and its interrupt
struct RadioState {
    /// The RADIO peripheral
    radio: RADIO,
    /// The timer scheduling the payload packet
    timer: RawTimer,
    /// The PPI channel scheduling delayed radio tasks
    ppi0: PpiChannel,
    /// The PPI channel starting TX timers or scheduling receive timeouts
    ppi1: PpiChannel,
    /// Whether RADIO has fired its externally visible completion event
    has_event: bool,
    /// The internal transition consumed by the next RADIO interrupt
    scheduled: ScheduledRadioOperation,
    /// The task waiting for RADIO completion
    waker: Option<Waker>,
    /// The radio requires the HF clock to stay running
    _clk: HfClock,
}
impl RadioState {
    /// Stages both packets and starts a complete timed extended-advertising transmission
    fn start_tx(&mut self, packets: (RawPacket, RawPacket), channels: (u8, u8), delay_us: u32) {
        // Reset radio and setup the state before the hardware or the interrupt handler can observe them
        self.shutdown();
        TX_ADV_EXT_IND.set(packets.0);
        TX_AUX_ADV_IND.set(packets.1);

        // Configure the transmit power and the symbol emitted when no packet bits are available
        self.radio.txpower.write(|writer| writer.txpower().pos8d_bm());
        self.radio.modecnf0.modify(|_, writer| writer.dtx().center());

        // Select logical address zero, which combines BASE0 with PREFIX0.AP0 for the advertising access address
        self.radio.txaddress.write(|writer| writer.txaddress().variant(0));
        // Configure the radio to start TX after ramp-up and disable the radio after transmission
        self.radio.shorts.write(|writer| writer.ready_start().enabled().end_disable().enabled());

        // Route the timer comparison to TXEN and the first READY event to the timer start task
        self.timer.configure_oneshot_1mhz();
        self.ppi0.disable();
        self.ppi0.set_event_timer_compare0(&self.timer);
        self.ppi0.set_task_radio_txen(&self.radio);
        self.ppi1.disable();
        self.ppi1.set_event_radio_ready(&self.radio);
        self.ppi1.set_task_timer_start(&self.timer);

        // Prepare the delayed comparison and discovery packet
        self.timer.prepare(delay_us);
        self.clear_radio_events();
        self.enter_channel(channels.0);
        // SAFETY: Static storage keeps the aligned packet alive for the complete EasyDMA transaction
        self.radio.packetptr.write(|writer| writer.packetptr().variant(TX_ADV_EXT_IND.raw_addr()));
        self.scheduled =
            ScheduledRadioOperation::TxScheduled { channel: channels.1, frequency: self.channel_frequency(channels.1) };

        // Publish the complete operation state and arm the interrupt
        atomic::compiler_fence(Ordering::Release);
        // SAFETY: RADIO has exactly one handler and the peripheral event is cleared before unmasking
        unsafe { NVIC::unmask(Interrupt::RADIO) };

        // Start the hardware tasks
        self.ppi0.enable();
        self.ppi1.enable();
        self.radio.tasks_txen.write(|writer| writer.tasks_txen().set_bit());
    }

    /// Starts an immediate reception whose ADDRESS event starts the scheduling timer
    fn start_rx(&mut self, channel: u8) {
        // Reset radio
        self.shutdown();

        // Accept logical address zero, which combines BASE0 with PREFIX0.AP0 for the advertising access address
        self.radio.rxaddresses.write(|writer| writer.addr0().enabled());
        // Configure the radio to start RX after ramp-up and disable after each packet
        self.radio.shorts.write(|writer| writer.ready_start().enabled().end_disable().enabled());

        // Setup the timer and route the received address to its start task
        self.timer.configure_1mhz();
        self.timer.prepare(u32::MAX);
        self.ppi0.set_event_radio_address(&self.radio);
        self.ppi0.set_task_timer_start(&self.timer);

        // Prepare the permanent EasyDMA buffer before RADIO can access it
        self.clear_radio_events();
        self.enter_channel(channel);
        // SAFETY: Static storage keeps the aligned writable packet alive for every RX transaction
        self.radio.packetptr.write(|writer| writer.packetptr().variant(RX_ADV_EXT_IND.raw_addr()));
        self.scheduled = ScheduledRadioOperation::RxScheduled;

        // Publish the discovery operation before RADIO can complete it
        atomic::compiler_fence(Ordering::Release);
        self.ppi0.enable();

        // SAFETY: RADIO has exactly one handler and the peripheral event is cleared before unmasking
        unsafe { NVIC::unmask(Interrupt::RADIO) };
        self.radio.tasks_rxen.write(|writer| writer.tasks_rxen().set_bit());
    }

    /// Starts a scheduled payload follow-up reception from the RADIO interrupt
    fn start_next_rx(&mut self, channel: u8, rxen_us: u32, timeout_us: u32) -> bool {
        /// Minimum time reserved for publishing software state and enabling PPI
        const GUARD_US: u32 = 50;

        // Keep both PPI routes inactive while their comparisons and endpoints are replaced
        self.ppi0.disable();
        self.ppi1.disable();
        self.timer.set_compare0(rxen_us);
        self.timer.set_compare1(timeout_us);

        // Route compare zero to RXEN and compare one to DISABLE
        self.ppi0.set_event_timer_compare0(&self.timer);
        self.ppi0.set_task_radio_rxen(&self.radio);
        self.ppi1.set_event_timer_compare1(&self.timer);
        self.ppi1.set_task_radio_disable(&self.radio);

        // Prepare the permanent payload buffer and announced channel before checking the remaining margin
        self.clear_radio_events();
        self.enter_channel(channel);
        // SAFETY: Static storage keeps the aligned writable packet alive for the complete EasyDMA operation
        self.radio.packetptr.write(|writer| writer.packetptr().variant(RX_AUX_ADV_IND.raw_addr()));

        // Reject a schedule whose enable comparison is too close or has already passed
        atomic::compiler_fence(Ordering::Release);
        let Some(true) = self.timer.counter().checked_add(GUARD_US).map(|guard_us| guard_us < rxen_us) else {
            return false;
        };

        // Enable the timeout before the guarded RXEN route
        atomic::compiler_fence(Ordering::Release);
        self.ppi1.enable();
        self.ppi0.enable();
        true
    }

    /// Completes an RX operation and returns `(ADV_EXT_IND, AUX_ADV_IND)` on success
    fn complete_rx(&mut self) -> Option<(RawPacket, RawPacket)> {
        // Validate packet and release the EasyDMA pointer before exposing the completed buffer to CPU code
        let valid = self.radio.events_end.read().bits() != 0 && self.radio.crcstatus.read().crcstatus().is_crcok();
        self.radio.packetptr.reset();

        // Get the packets from the DMA memory
        atomic::compiler_fence(Ordering::Acquire);
        match valid {
            true => Some((RX_ADV_EXT_IND.get(), RX_AUX_ADV_IND.get())),
            false => None,
        }
    }

    /// Returns RADIO and its scheduling resources to a clean inactive state
    fn shutdown(&mut self) {
        // Prevent the completion handler and PPI from observing teardown
        NVIC::mask(Interrupt::RADIO);
        self.ppi0.disable();
        self.ppi1.disable();
        self.timer.stop();

        // Wait until EasyDMA has released its packet storage
        if !self.radio.state.read().state().is_disabled() {
            self.radio.events_disabled.reset();
            self.radio.tasks_disable.write(|writer| writer.tasks_disable().set_bit());
            while self.radio.events_disabled.read().bits() == 0 {
                core::hint::spin_loop();
            }
        }

        // Remove every transient timer, packet, and role-specific configuration
        self.timer.reset_compare_event();
        self.timer.reset_compare1_event();
        self.timer.reset_shortcuts();
        self.radio.packetptr.reset();

        // Reset the radio events
        atomic::compiler_fence(Ordering::Acquire);
        self.radio.rxaddresses.reset();
        self.radio.txaddress.reset();
        self.radio.shorts.reset();
        self.clear_radio_events();

        // Discard pending completion state before the next action installs its own waker
        self.has_event = false;
        self.scheduled = ScheduledRadioOperation::None;

        // Reset the RX buffers so they don't hold potentially valid packets anymore
        RX_ADV_EXT_IND.set(RawPacket::empty());
        RX_AUX_ADV_IND.set(RawPacket::empty());
    }

    /// Clears the RADIO events used by a BLE operation
    fn clear_radio_events(&mut self) {
        // Clear pending event registers
        self.radio.events_ready.reset();
        self.radio.events_address.reset();
        self.radio.events_end.reset();
        self.radio.events_disabled.reset();

        // Discard a stale pending invocation after clearing its peripheral event source
        NVIC::unpend(Interrupt::RADIO);
    }

    /// Converts a BLE channel to its MHz offset from 2400 MHz
    fn channel_frequency(&self, channel: u8) -> u8 {
        // Primary channels 37, 38, and 39 use 2402, 2426, and 2480 MHz respectively; data channels 0 through 10 use
        // `2404 + 2C` MHz and channels 11 through 36 use `2406 + 2C` MHz to leave 2426 MHz for primary channel 38
        match channel {
            37 => 2,
            38 => 26,
            39 => 80,
            idx @ ..=10 => idx.wrapping_mul(2).wrapping_add(4),
            idx @ ..=36 => idx.wrapping_mul(2).wrapping_add(6),
            _ => panic!("invalid channel index"),
        }
    }

    /// Configures the RF frequency and whitening state for a BLE channel
    fn enter_channel(&mut self, channel: u8) {
        // Convert the channel index before applying its frequency and whitening seed
        let frequency = self.channel_frequency(channel);
        // SAFETY: Every BLE frequency offset fits the `0b0XXX_XXXX` field
        self.radio.frequency.write(|writer| writer.frequency().variant(frequency).map().default());
        // SAFETY: BLE channel indices fit the writable `0b00XX_XXXX` field
        self.radio.datawhiteiv.write(|writer| writer.datawhiteiv().variant(channel));
    }

    /// Polls the shared RADIO completion interrupt
    fn poll_event(&mut self, context: &mut Context<'_>) -> bool {
        // Reset and return the event after retaining the latest task waker
        self.waker = Some(context.waker().clone());
        mem::take(&mut self.has_event)
    }

    /// Processes one RADIO interrupt and returns a task that must be woken
    fn handle_interrupt(&mut self) -> Option<Waker> {
        let rx_valid = self.radio.events_end.read().bits() != 0 && self.radio.crcstatus.read().crcstatus().is_crcok();
        self.radio.events_disabled.reset();

        let scheduled = mem::take(&mut self.scheduled);
        match scheduled {
            // An ADV_EXT_IND TX has been completed, and a subsequent AUX_ADV_IND is scheduled
            ScheduledRadioOperation::TxScheduled { channel, frequency } => {
                // Stop payload READY from restarting the one-shot timer after its comparison and release the completed
                // discovery DMA operation before installing the scheduled payload
                self.ppi1.disable();
                self.radio.packetptr.reset();
                atomic::compiler_fence(Ordering::Acquire);

                // Set the next packet
                // SAFETY: The prevalidated BLE channel frequency fits the `0b0XXX_XXXX` field
                self.radio.frequency.write(|writer| writer.frequency().variant(frequency).map().default());
                // SAFETY: The prevalidated BLE channel fits the writable `0b00XX_XXXX` field
                self.radio.datawhiteiv.write(|writer| writer.datawhiteiv().variant(channel));
                // SAFETY: Static storage keeps the aligned packet alive for the complete EasyDMA transaction
                self.radio.packetptr.write(|writer| writer.packetptr().variant(TX_AUX_ADV_IND.raw_addr()));

                // Do NOT yield the waker yet as the follow-up operation is still pending
                atomic::compiler_fence(Ordering::Release);
                return None;
            }
            // An ADV_EXT_IND RX has been completed, and a subsequent AUX_ADV_IND is expected
            ScheduledRadioOperation::RxScheduled => 'start_followup_rx: {
                // Release and copy the discovery DMA buffer before delegating its semantic scheduling
                self.radio.packetptr.reset();
                atomic::compiler_fence(Ordering::Acquire);

                // Validate and parse the received ADV_EXT_IND
                let true = rx_valid else {
                    break 'start_followup_rx;
                };
                let Some(adv_ext_ind) = AdvExtInd::from_binary(RX_ADV_EXT_IND.get()) else {
                    break 'start_followup_rx;
                };
                let Some(next) = PendingAuxAdvInd::new(adv_ext_ind) else {
                    break 'start_followup_rx;
                };

                // Start the RX schedule if it is not already too late
                let true = self.start_next_rx(next.channel(), next.rxen_us(), next.timeout_us()) else {
                    break 'start_followup_rx;
                };

                // Update state and start the AUX_ADV_IND RX
                self.scheduled = ScheduledRadioOperation::None;
                atomic::compiler_fence(Ordering::Release);

                // Enable the timeout before the guarded RXEN route
                self.ppi1.enable();
                self.ppi0.enable();

                // Do NOT yield the waker yet as the follow-up operation is still pending
                return None;
            }
            ScheduledRadioOperation::None => {
                // No follow-ups to do here
            }
        }

        // Deliver invalid discovery RX, completed payload RX, and completed two-packet TX events
        NVIC::mask(Interrupt::RADIO);
        self.has_event = true;
        self.waker.take()
    }
}

/// The raw radio peripheral configured for BLE beacon transmission
pub struct BleRadio {
    _private: (),
}
impl BleRadio {
    /// Initializes the RADIO for BLE extended advertising
    pub fn new(radio: RADIO, timer: RawTimer, ppi0: PpiChannel, ppi1: PpiChannel, clk: HfClock) -> Self {
        /// The BLE advertising access address shifted for a three-byte RADIO base
        const ADVERTISING_ACCESS_ADDRESS_BASE: u32 = 0x89BE_D600;
        /// The prefix byte completing the BLE advertising access address
        const ADVERTISING_ACCESS_ADDRESS_PREFIX: u8 = 0x8E;
        /// The polynomial used by the BLE advertising CRC
        const BLUETOOTH_CRC_POLYNOMIAL: u32 = 0x0000_065B;
        /// The initial value used by the BLE advertising CRC
        const ADVERTISING_CRC_INITIAL_VALUE: u32 = 0x55_55_55;

        // Ensure the peripheral is powered and configure the shared BLE 1M PHY behavior
        radio.power.write(|writer| writer.power().enabled());
        radio.mode.write(|writer| writer.mode().ble_1mbit());
        radio.modecnf0.write(|writer| writer.ru().fast());

        // `PCNF0 = 0b0TT0_0RPP_CC0I_SSSS_0000_000H_0000_LLLL` encodes TERMLEN T, CRC inclusion R, preamble P, CILEN C,
        // S1 inclusion I, S1 length S, S0 length H, and LENGTH width L; T = 0, C = 0, I = 0, and S = 0 disable unused
        // fields, R = 0 excludes CRC, P = 0 selects the LE 1M preamble, H = 1 selects one header byte, and L = 8
        // selects one length byte
        radio.pcnf0.write(|writer| {
            // SAFETY: `0b1000` fits the `0bXXXX` LFLEN field
            writer.lflen().variant(8).s0len().set_bit().s1len().variant(0).plen()._8bit().crcinc().exclude()
        });
        // `PCNF1 = 0b0000_00WE_0000_0BBB_SSSS_SSSS_MMMM_MMMM` encodes whitening W, endianness E, base length B, static
        // length S, and maximum length M; W = 1 enables whitening, E = 0 selects little-endian processing, B = 3
        // selects a three-byte base, S = 0 adds no static bytes, and M = 255 permits the full payload
        radio.pcnf1.write(|writer| {
            // SAFETY: The values fit their fields and describe the BLE packet layout
            writer.maxlen().variant(255).statlen().variant(0).balen().variant(3).endian().little().whiteen().enabled()
        });

        // Prefix P = 0x8E and three-byte base B = 0x89BE_D6 select numeric access address 0x8E89_BED6; the RADIO
        // transmits this multi-octet BLE field least-significant octet first as `[0xD6, 0xBE, 0x89, 0x8E]`
        // SAFETY: Every bit is valid in the base address field
        radio.base0.write(|writer| writer.base0().variant(ADVERTISING_ACCESS_ADDRESS_BASE));
        // SAFETY: Every bit is valid in the address prefix field
        radio.prefix0.write(|writer| writer.ap0().variant(ADVERTISING_ACCESS_ADDRESS_PREFIX));
        // Generate a three-byte CRC over the PDU while excluding the radio access address
        radio.crccnf.write(|writer| writer.len().three().skipaddr().skip());
        // SAFETY: The BLE polynomial fits the `0x00XX_XXXX` field
        radio.crcpoly.write(|writer| writer.crcpoly().variant(BLUETOOTH_CRC_POLYNOMIAL));
        // SAFETY: The BLE advertising value fits the `0x00XX_XXXX` field
        radio.crcinit.write(|writer| writer.crcinit().variant(ADVERTISING_CRC_INITIAL_VALUE));

        // Reset the interrupts and enable the RADIO DISABLED interrupt without arming it
        NVIC::mask(Interrupt::RADIO);
        radio.intenclr.write(|writer| writer.disabled().clear());
        radio.events_disabled.reset();
        NVIC::unpend(Interrupt::RADIO);
        radio.intenset.write(|writer| writer.disabled().set());

        // Setup shared state
        let scheduled = ScheduledRadioOperation::None;
        let state = RadioState { radio, timer, ppi0, ppi1, has_event: false, scheduled, waker: None, _clk: clk };
        RADIO_STATE.set(Some(state));

        // Return thin handle
        Self { _private: () }
    }

    /// Stages both packets and starts a complete timed extended-advertising transmission
    pub(in crate::ble) fn start_tx(&mut self, packets: (RawPacket, RawPacket), channels: (u8, u8), delay_us: u32) {
        self.update_state(|state| state.start_tx(packets, channels, delay_us));
    }

    /// Starts an immediate reception whose ADDRESS event starts the scheduling timer
    pub(in crate::ble) fn start_rx(&mut self, channel: u8) {
        self.update_state(|state| state.start_rx(channel));
    }

    /// Completes an RX operation and returns `(ADV_EXT_IND, AUX_ADV_IND)` on success
    pub(in crate::ble) fn complete_rx(&mut self) -> Option<(RawPacket, RawPacket)> {
        self.update_state(RadioState::complete_rx)
    }

    /// Returns RADIO and its scheduling resources to a clean inactive state
    pub(in crate::ble) fn shutdown(&mut self) {
        self.update_state(RadioState::shutdown);
    }

    /// Polls the shared RADIO completion interrupt
    pub(in crate::ble) fn poll_event(&mut self, context: &mut Context<'_>) -> bool {
        self.update_state(|state| state.poll_event(context))
    }

    /// Runs an operation with the initialized peripheral state
    fn update_state<Result, Operation>(&mut self, operation: Operation) -> Result
    where
        Operation: FnOnce(&mut RadioState) -> Result,
    {
        RADIO_STATE.update(|state| {
            // The shared state must be set at this point
            let state = state.as_mut().expect("BleRadio must retain its initialized peripheral state");
            operation(state)
        })
    }
}
impl Drop for BleRadio {
    fn drop(&mut self) {
        self.shutdown();
        NVIC::mask(Interrupt::RADIO);
        if let Some(state) = RADIO_STATE.update(Option::take) {
            // Disable interrupts
            state.radio.intenclr.write(|writer| writer.disabled().clear());
        };
    }
}

#[interrupt]
#[allow(non_snake_case, reason = "interrupt handler name is well-defined")]
fn RADIO() {
    // Access the shared radio state
    let waker = RADIO_STATE.update(|state| {
        // Get the shared state, otherwise just disable the interrupt and return
        let Some(state) = state.as_mut() else {
            NVIC::mask(Interrupt::RADIO);
            return None;
        };

        // Delegate interrupt operations to the shared state
        state.handle_interrupt()
    });

    // Wake the waker if there is something to wake
    if let Some(waker) = waker {
        waker.wake();
    }
}
