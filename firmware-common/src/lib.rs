//! Shared DM-MC-02 USB console, CAN FD transport and bus telemetry.

#![no_std]
#![forbid(unsafe_code)]

pub mod line;

#[cfg(target_os = "none")]
pub mod can;
#[cfg(target_os = "none")]
pub mod usb;

#[cfg(target_os = "none")]
pub mod runtime;
