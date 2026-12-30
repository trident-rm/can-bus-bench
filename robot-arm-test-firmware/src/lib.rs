//! Host checks for the arm control path without the STM32 runtime.
#![no_std]
#![forbid(unsafe_code)]
#[cfg(test)]
mod console;
#[cfg(test)]
mod schedule;
#[cfg(test)]
mod sequence;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod torque;
