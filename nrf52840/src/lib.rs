#![no_std]
#![doc = include_str!("../README.md")]
// Clippy lints
#![warn(clippy::large_stack_arrays)]
#![warn(clippy::arithmetic_side_effects)]
#![warn(clippy::unwrap_used)]
#![warn(clippy::indexing_slicing)]
#![warn(clippy::todo)]
#![warn(clippy::unimplemented)]
#![warn(clippy::allow_attributes_without_reason)]
#![warn(clippy::cognitive_complexity)]

mod cell;

pub mod ble;
pub mod hal;

pub use crate::ble::radio::BleRadio;
pub use crate::ble::rx::BleBeaconRxRadio;
pub use crate::ble::tx::BleBeaconTxRadio;
