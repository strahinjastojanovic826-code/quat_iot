use crate::error::QuatError;
use crate::quat::Quat;

/// Fixed-capacity `no_std` ring (FIFO) buffer storing 4 quats per backing byte.
/// Supports up to `MAX_BYTES * 4` quats without heap allocation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QuatRingBuffer<const MAX_BYTES: usize> {
    data: [u8; MAX_BYTES],
    head: usize,
    tail: usize,
    len: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WatermarkConfig {
    pub low: usize,
    pub high: usize,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StreamStats {
    pub pushed: u64,
    pub popped: u64,
    pub overwritten: u64,
    pub high_watermark_hits: u64,
}


impl<const MAX_BYTES: usize> Default for QuatRingBuffer<MAX_BYTES> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_BYTES: usize> QuatRingBuffer<MAX_BYTES> {
    /// Creates an empty quaternary ring buffer backed by `MAX_BYTES` bytes.
    pub const fn new() -> Self {
        Self {
            data: [0u8; MAX_BYTES],
            head: 0,
            tail: 0,
            len: 0,
        }
    }

    /// Returns the maximum number of quats that can be held simultaneously.
    pub const fn capacity(&self) -> usize {
        MAX_BYTES.saturating_mul(4)
    }

    /// Returns the number of quats currently queued.
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns `true` if the ring buffer contains no quats.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns `true` if the ring buffer cannot accept more quats without popping or overwriting.
    pub const fn is_full(&self) -> bool {
        self.len >= self.capacity()
    }

    /// Resets the ring buffer to empty state.
    pub fn clear(&mut self) {
        self.data.fill(0);
        self.head = 0;
        self.tail = 0;
        self.len = 0;
    }

    fn write_slot(&mut self, slot: usize, quat: Quat) -> Result<(), QuatError> {
        let cap = self.capacity();
        if slot >= cap {
            return Err(QuatError::IndexOutOfBounds {
                index: slot,
                len: cap,
            });
        }
        let byte_idx = slot / 4;
        let shift = (slot % 4) * 2;
        let mask = !(0b11u8 << shift);
        self.data[byte_idx] = (self.data[byte_idx] & mask) | (quat.as_u8() << shift);
        Ok(())
    }

    fn read_slot(&self, slot: usize) -> Result<Quat, QuatError> {
        let cap = self.capacity();
        if slot >= cap {
            return Err(QuatError::IndexOutOfBounds {
                index: slot,
                len: cap,
            });
        }
        let byte_idx = slot / 4;
        let shift = (slot % 4) * 2;
        let raw = (self.data[byte_idx] >> shift) & 0b11;
        Quat::from_u8(raw)
    }

    /// Enqueues a single `Quat` at the tail. Returns `Err(QuatError::BufferFull)` if full.
    pub fn push(&mut self, quat: Quat) -> Result<(), QuatError> {
        let cap = self.capacity();
        if cap == 0 || self.len >= cap {
            return Err(QuatError::BufferFull);
        }
        self.write_slot(self.tail, quat)?;
        self.tail = (self.tail + 1) % cap;
        self.len += 1;
        Ok(())
    }

    /// Enqueues a `Quat` at the tail, overwriting the oldest element if full.
    /// Returns the evicted `Quat` if an overwrite occurred.
    pub fn push_overwrite(&mut self, quat: Quat) -> Result<Option<Quat>, QuatError> {
        let cap = self.capacity();
        if cap == 0 {
            return Err(QuatError::BufferFull);
        }
        let evicted = if self.len == cap {
            let old = self.read_slot(self.head)?;
            self.head = (self.head + 1) % cap;
            self.len -= 1;
            Some(old)
        } else {
            None
        };
        self.push(quat)?;
        Ok(evicted)
    }

    /// Dequeues and returns the oldest `Quat` from the head.
    pub fn pop(&mut self) -> Result<Quat, QuatError> {
        let cap = self.capacity();
        if self.len == 0 || cap == 0 {
            return Err(QuatError::BufferEmpty);
        }
        let quat = self.read_slot(self.head)?;
        self.write_slot(self.head, Quat::Zero)?;
        self.head = (self.head + 1) % cap;
        self.len -= 1;
        Ok(quat)
    }

    /// Peeks at the oldest `Quat` without removing it.
    pub fn peek(&self) -> Result<Quat, QuatError> {
        if self.len == 0 {
            return Err(QuatError::BufferEmpty);
        }
        self.read_slot(self.head)
    }

    /// Peeks at the `offset`-th element from the head (`0` is the oldest element) without removing it.
    pub fn peek_at(&self, offset: usize) -> Result<Quat, QuatError> {
        if offset >= self.len {
            return Err(QuatError::IndexOutOfBounds {
                index: offset,
                len: self.len,
            });
        }
        let cap = self.capacity();
        let slot = (self.head + offset) % cap;
        self.read_slot(slot)
    }

    /// Pops up to `out.len()` elements into `out` and returns how many quats were read.
    pub fn drain_into(&mut self, out: &mut [Quat]) -> usize {
        let mut count = 0;
        for slot in out.iter_mut() {
            match self.pop() {
                Ok(q) => {
                    *slot = q;
                    count += 1;
                }
                Err(_) => break,
            }
        }
        count
    }

    /// Pushes as many quats as fit from `input` and returns how many were accepted.
    pub fn push_stream(&mut self, input: &[Quat]) -> usize {
        let mut written = 0;
        for &q in input {
            if self.push(q).is_err() {
                break;
            }
            written += 1;
        }
        written
    }

    /// Checks whether current occupancy reached or exceeded `wm.high`.
    #[inline]
    pub const fn is_above_high_watermark(&self, wm: WatermarkConfig) -> bool {
        self.len >= wm.high
    }

    /// Checks whether current occupancy dropped to or below `wm.low`.
    #[inline]
    pub const fn is_below_low_watermark(&self, wm: WatermarkConfig) -> bool {
        self.len <= wm.low
    }

    /// Pushes a quat while updating streaming counters and watermark hit metrics.
    pub fn push_tracked(
        &mut self,
        quat: Quat,
        wm: Option<WatermarkConfig>,
        stats: &mut StreamStats,
    ) -> Result<(), QuatError> {
        self.push(quat)?;
        stats.pushed = stats.pushed.saturating_add(1);
        if let Some(cfg) = wm {
            if self.len >= cfg.high {
                stats.high_watermark_hits = stats.high_watermark_hits.saturating_add(1);
            }
        }
        Ok(())
    }

    /// Overwrite-push variant that tracks evictions and watermark crossings.
    pub fn push_overwrite_tracked(
        &mut self,
        quat: Quat,
        wm: Option<WatermarkConfig>,
        stats: &mut StreamStats,
    ) -> Result<Option<Quat>, QuatError> {
        let evicted = self.push_overwrite(quat)?;
        stats.pushed = stats.pushed.saturating_add(1);
        if evicted.is_some() {
            stats.overwritten = stats.overwritten.saturating_add(1);
        }
        if let Some(cfg) = wm {
            if self.len >= cfg.high {
                stats.high_watermark_hits = stats.high_watermark_hits.saturating_add(1);
            }
        }
        Ok(evicted)
    }
}