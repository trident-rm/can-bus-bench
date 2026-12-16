use can_bus_core::{to_classic, to_fd};
use can_frame::Frame;
use dm_mc02::{FdCanRx, FdCanTx, Received};

pub fn receive_fd(rx: &FdCanRx) -> impl Iterator<Item = (Frame, u64)> + '_ {
    rx.receive_batch().filter_map(|(received, at)| {
        let frame = match received {
            Received::Classic(frame) => frame,
            Received::Fd(frame) => to_classic(&frame)?,
        };
        Some((frame, at.as_micros()))
    })
}

pub fn try_write_fd(tx: &mut FdCanTx, frame: &Frame) -> bool {
    to_fd(frame).is_some_and(|frame| tx.try_write_fd(frame))
}
