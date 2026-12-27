// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Transmit queue: the outbox the device logic encodes into, drained by the
//! link in the same loop.

use kiseki_fw_core::{Outbox, OutboxFull, REPLY_RESERVE};
use kiseki_proto::MIN_LINK_MESSAGE;

const SLOTS: usize = 8;

/// A ring of datagrams.
pub struct TxQueue {
    buf: [[u8; MIN_LINK_MESSAGE]; SLOTS],
    len: [u8; SLOTS],
    head: usize,
    count: usize,
}

impl TxQueue {
    /// Empty.
    pub const fn new() -> Self {
        Self {
            buf: [[0; MIN_LINK_MESSAGE]; SLOTS],
            len: [0; SLOTS],
            head: 0,
            count: 0,
        }
    }

    /// Free slots. A request is handled only while one is free, so its
    /// reply always has room.
    pub fn free(&self) -> usize {
        SLOTS - self.count
    }

    /// Nothing waits: a stream's batch may go in (`Outbox::grant_stream`).
    /// An image without an accelerometer has no use for it.
    #[allow(dead_code)]
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Drop everything (the session ended).
    pub fn clear(&mut self) {
        self.count = 0;
    }

    /// The oldest datagram.
    pub fn front(&self) -> Option<&[u8]> {
        if self.count == 0 {
            return None;
        }
        let i = self.head % SLOTS;
        self.buf.get(i)?.get(..usize::from(*self.len.get(i)?))
    }

    /// Drop the oldest datagram.
    pub fn pop(&mut self) {
        if self.count > 0 {
            self.head = (self.head + 1) % SLOTS;
            self.count -= 1;
        }
    }
}

impl Outbox for TxQueue {
    fn grant(&mut self) -> Result<&mut [u8], OutboxFull> {
        if self.count >= SLOTS {
            return Err(OutboxFull);
        }
        let i = (self.head + self.count) % SLOTS;
        self.buf.get_mut(i).map(|b| &mut b[..]).ok_or(OutboxFull)
    }

    fn grant_topic(&mut self) -> Result<&mut [u8], OutboxFull> {
        if self.free() <= REPLY_RESERVE {
            return Err(OutboxFull);
        }
        self.grant()
    }

    fn commit(&mut self, len: usize) {
        if self.count < SLOTS {
            let i = (self.head + self.count) % SLOTS;
            if let Some(l) = self.len.get_mut(i) {
                *l = len.min(MIN_LINK_MESSAGE) as u8;
            }
            self.count += 1;
        }
    }
}
