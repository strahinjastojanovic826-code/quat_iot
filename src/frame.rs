use crate::buffer::QuatBuffer;
use crate::error::QuatError;

/// Computes CRC-8 (polynomial `0x07`, init `0x00`) over a byte slice.
pub fn crc8(bytes: &[u8]) -> u8 {
    let mut crc: u8 = 0x00;
    for &b in bytes {
        crc ^= b;
        for _ in 0..8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

pub const PROTO_VERSION_V1: u8 = 1;

/// Computes CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`) over a byte slice.
pub fn crc16_ccitt(bytes: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in bytes {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameMeta {
    pub version: u8,
    pub flags: u8,
    pub seq: u16,
    pub quat_count: usize,
}

/// Compact IoT wire frame format:
/// `[ quat_count: u8 | packed_payload: [u8; payload_len] | crc8: u8 ]`
///
/// Supported payload size per frame is up to `MAX_BYTES` (`<= 255` bytes, up to `MAX_BYTES * 4` quats).
pub struct QuatFrame<const MAX_BYTES: usize>;

impl<const MAX_BYTES: usize> QuatFrame<MAX_BYTES> {
    /// Inspects the header of a wire frame and returns the declared quat count.
    pub fn peek_quat_count(wire: &[u8]) -> Result<usize, QuatError> {
        if wire.len() < 2 {
            return Err(QuatError::InvalidFrameLength);
        }
        Ok(wire[0] as usize)
    }

    /// Encodes a `QuatBuffer` into `out_wire` and returns the total written byte length.
    pub fn encode<const BUF_BYTES: usize>(
        buffer: &QuatBuffer<BUF_BYTES>,
        out_wire: &mut [u8],
    ) -> Result<usize, QuatError> {
        let payload = buffer.as_bytes();
        if payload.len() > MAX_BYTES || buffer.len() > u8::MAX as usize {
            return Err(QuatError::InvalidFrameLength);
        }

        let total_len = 1 + payload.len() + 1;
        if out_wire.len() < total_len {
            return Err(QuatError::BufferFull);
        }

        out_wire[0] = buffer.len() as u8;
        out_wire[1..1 + payload.len()].copy_from_slice(payload);
        let checksum = crc8(&out_wire[..1 + payload.len()]);
        out_wire[1 + payload.len()] = checksum;

        Ok(total_len)
    }

    /// Encodes a `QuatBuffer` directly into a target `QuatBuffer` of wire bytes
    /// (packing each wire byte as 4 quats is not applicable here; use `encode` for raw wire bytes).
    /// This helper writes the framed wire bytes into a `QuatBuffer<WIRE_BYTES>` only if you pack
    /// raw bytes externally; for direct byte slice output, prefer `encode`.
    pub fn encoded_len<const BUF_BYTES: usize>(buffer: &QuatBuffer<BUF_BYTES>) -> Result<usize, QuatError> {
        let payload_len = buffer.as_bytes().len();
        if payload_len > MAX_BYTES || buffer.len() > u8::MAX as usize {
            return Err(QuatError::InvalidFrameLength);
        }
        Ok(1 + payload_len + 1)
    }

    /// Validates CRC-8 and decodes a wire frame into a `QuatBuffer`.
    pub fn decode(wire: &[u8]) -> Result<QuatBuffer<MAX_BYTES>, QuatError> {
        if wire.len() < 2 {
            return Err(QuatError::InvalidFrameLength);
        }

        let quat_count = wire[0] as usize;
        let expected_payload_len = quat_count.div_ceil(4);
        if expected_payload_len > MAX_BYTES {
            return Err(QuatError::InvalidFrameLength);
        }

        let expected_total_len = 1 + expected_payload_len + 1;
        if wire.len() != expected_total_len {
            return Err(QuatError::InvalidFrameLength);
        }

        let actual_crc = wire[wire.len() - 1];
        let computed_crc = crc8(&wire[..wire.len() - 1]);
        if actual_crc != computed_crc {
            return Err(QuatError::CrcMismatch {
                expected: computed_crc,
                actual: actual_crc,
            });
        }

        let payload = &wire[1..1 + expected_payload_len];
        QuatBuffer::from_raw_bytes(payload, quat_count)
    }
}

impl<const MAX_BYTES: usize> QuatFrame<MAX_BYTES> {
    /// Wire layout v1:
    /// `[version: u8 | flags: u8 | seq_be: [u8; 2] | quat_count: u8 | payload: [u8; payload_len] | crc16_be: [u8; 2]]`
    /// Total overhead = 7 bytes (`1 + 1 + 2 + 1 + 2`).
    pub fn encode_v1<const BUF_BYTES: usize>(
        &self,
        buffer: &QuatBuffer<BUF_BYTES>,
        flags: u8,
        seq: u16,
        out_wire: &mut [u8],
    ) -> Result<usize, QuatError> {
        let payload = buffer.as_bytes();
        let quat_count_u8 = u8::try_from(buffer.len()).map_err(|_| QuatError::CapacityOverflow)?;
        if payload.len() > MAX_BYTES {
            return Err(QuatError::InvalidFrameLength);
        }

        let total_len = 5usize
            .checked_add(payload.len())
            .and_then(|n| n.checked_add(2))
            .ok_or(QuatError::CapacityOverflow)?;

        if out_wire.len() < total_len {
            return Err(QuatError::BufferFull);
        }

        out_wire[0] = PROTO_VERSION_V1;
        out_wire[1] = flags;
        out_wire[2..4].copy_from_slice(&seq.to_be_bytes());
        out_wire[4] = quat_count_u8;
        out_wire[5..5 + payload.len()].copy_from_slice(payload);

        let crc = crc16_ccitt(&out_wire[..5 + payload.len()]);
        out_wire[5 + payload.len()..total_len].copy_from_slice(&crc.to_be_bytes());

        Ok(total_len)
    }

    /// Validates version, frame length, sequence number (if `expected_seq` is `Some`), and CRC-16.
    pub fn decode_v1(
        &self,
        wire: &[u8],
        expected_seq: Option<u16>,
    ) -> Result<(FrameMeta, QuatBuffer<MAX_BYTES>), QuatError> {
        if wire.len() < 7 {
            return Err(QuatError::InvalidFrameLength);
        }

        let version = wire[0];
        if version != PROTO_VERSION_V1 {
            return Err(QuatError::UnsupportedVersion {
                expected: PROTO_VERSION_V1,
                actual: version,
            });
        }

        let flags = wire[1];
        let seq = u16::from_be_bytes([wire[2], wire[3]]);
        if let Some(exp) = expected_seq {
            if seq != exp {
                return Err(QuatError::SequenceMismatch {
                    expected: exp,
                    actual: seq,
                });
            }
        }

        let quat_count = wire[4] as usize;
        let payload_len = quat_count.div_ceil(4);
        if payload_len > MAX_BYTES {
            return Err(QuatError::InvalidFrameLength);
        }

        let total_len = 5 + payload_len + 2;
        if wire.len() != total_len {
            return Err(QuatError::InvalidFrameLength);
        }

        let actual_crc = u16::from_be_bytes([wire[total_len - 2], wire[total_len - 1]]);
        let expected_crc = crc16_ccitt(&wire[..total_len - 2]);
        if actual_crc != expected_crc {
            return Err(QuatError::Crc16Mismatch {
                expected: expected_crc,
                actual: actual_crc,
            });
        }

        let payload = &wire[5..5 + payload_len];
        let buf = QuatBuffer::from_raw_bytes(payload, quat_count)?;
        Ok((
            FrameMeta {
                version,
                flags,
                seq,
                quat_count,
            },
            buf,
        ))
    }
}

pub const FRAME_FLAG_NONE: u8 = 0;
pub const FRAME_FLAG_FRAG_START: u8 = 1 << 0;
pub const FRAME_FLAG_FRAG_CONT: u8 = 1 << 1;
pub const FRAME_FLAG_FRAG_END: u8 = 1 << 2;

const ESC_BYTE: u8 = 0x7D;
const ESC_XOR: u8 = 0x20;
const DELIM_BYTE: u8 = 0x7E;

/// Encodes an arbitrary byte frame with delimiter `0x7E` and byte stuffing (`0x7D` escape).
/// Useful for UART, RS-485, or byte-stream transports without out-of-band length lines.
pub fn encode_delimited(raw_frame: &[u8], out: &mut [u8]) -> Result<usize, QuatError> {
    let mut pos = 0usize;
    if out.is_empty() {
        return Err(QuatError::BufferFull);
    }
    out[pos] = DELIM_BYTE;
    pos += 1;

    for &b in raw_frame {
        if b == DELIM_BYTE || b == ESC_BYTE {
            if pos.checked_add(2).map_or(true, |n| n > out.len()) {
                return Err(QuatError::BufferFull);
            }
            out[pos] = ESC_BYTE;
            out[pos + 1] = b ^ ESC_XOR;
            pos += 2;
        } else {
            if pos >= out.len() {
                return Err(QuatError::BufferFull);
            }
            out[pos] = b;
            pos += 1;
        }
    }

    if pos >= out.len() {
        return Err(QuatError::BufferFull);
    }
    out[pos] = DELIM_BYTE;
    pos += 1;

    Ok(pos)
}

/// Decodes a single delimited frame (`0x7E ... 0x7E`) into `out` and returns
/// `(decoded_len, consumed_input_bytes)`.
pub fn decode_delimited(stream: &[u8], out: &mut [u8]) -> Result<(usize, usize), QuatError> {
    let start = stream
        .iter()
        .position(|&b| b == DELIM_BYTE)
        .ok_or(QuatError::InvalidDelimiter)?;

    let mut i = start + 1;
    let mut out_pos = 0usize;
    let mut found_end = false;

    while i < stream.len() {
        let b = stream[i];
        if b == DELIM_BYTE {
            found_end = true;
            i += 1;
            break;
        }

        if b == ESC_BYTE {
            i += 1;
            if i >= stream.len() {
                return Err(QuatError::InvalidDelimiter);
            }
            if out_pos >= out.len() {
                return Err(QuatError::BufferFull);
            }
            out[out_pos] = stream[i] ^ ESC_XOR;
            out_pos += 1;
        } else {
            if out_pos >= out.len() {
                return Err(QuatError::BufferFull);
            }
            out[out_pos] = b;
            out_pos += 1;
        }

        i += 1;
    }

    if !found_end {
        return Err(QuatError::InvalidFrameLength);
    }

    Ok((out_pos, i))
}

/// Fixed-capacity `no_std` reassembler for multi-fragment payloads up to `TOTAL_BYTES`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FrameReassembler<const TOTAL_BYTES: usize> {
    buf: [u8; TOTAL_BYTES],
    written: usize,
    next_frag_idx: u8,
    active: bool,
}

impl<const TOTAL_BYTES: usize> Default for FrameReassembler<TOTAL_BYTES> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const TOTAL_BYTES: usize> FrameReassembler<TOTAL_BYTES> {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; TOTAL_BYTES],
            written: 0,
            next_frag_idx: 0,
            active: false,
        }
    }

    pub fn reset(&mut self) {
        self.buf.fill(0);
        self.written = 0;
        self.next_frag_idx = 0;
        self.active = false;
    }

    /// Feeds a fragment `(frag_idx, is_last, chunk)`. Returns `Ok(Some(&[u8]))`
    /// when the final fragment completes the payload.
    pub fn push_fragment(
        &mut self,
        frag_idx: u8,
        is_last: bool,
        chunk: &[u8],
    ) -> Result<Option<&[u8]>, QuatError> {
        if frag_idx == 0 {
            self.reset();
            self.active = true;
        } else if !self.active || frag_idx != self.next_frag_idx {
            self.reset();
            return Err(QuatError::InvalidFragment);
        }

        let end_pos = self
            .written
            .checked_add(chunk.len())
            .ok_or(QuatError::CapacityOverflow)?;
        if end_pos > TOTAL_BYTES {
            self.reset();
            return Err(QuatError::ReassemblyOverflow);
        }

        self.buf[self.written..end_pos].copy_from_slice(chunk);
        self.written = end_pos;
        self.next_frag_idx = frag_idx.saturating_add(1);

        if is_last {
            let completed = &self.buf[..self.written];
            self.active = false;
            Ok(Some(completed))
        } else {
            Ok(None)
        }
    }
}