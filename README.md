# quat_iot

A `#![no_std]` Rust library for IoT and embedded devices that packs 2-bit quaternary values (`00`, `01`, `10`, `11`, corresponding to `0..=3`) into compact byte buffers, saving up to **75% memory** compared to storing one quaternary value per `u8` byte.

## Features

- **`no_std` & Zero Heap Allocation:** Designed with fixed-size const-generic buffers for resource-constrained microcontrollers.
- **75% Memory Savings:** Packs 4 quats (2 bits each) into every single `u8` byte.
- **2-Bit Quaternary Type (`Quat`):** Conversions from `u8` and bit pairs, plus 2-bit bitwise operations (`bit_and`, `bit_or`, `bit_xor`, `bit_not`).
- **Compact Buffer (`QuatBuffer<const MAX_BYTES: usize>`):** Supports `push`, `pop`, `get`, `set`, `push_slice`, `map_in_place`, `as_bytes`, `from_raw_bytes`, and an `ExactSizeIterator` implementation.
- **Ring Buffer (`QuatRingBuffer<const MAX_BYTES: usize>`):** Fixed-capacity FIFO queue with `push`, `push_overwrite`, `pop`, and `peek` for streaming telemetry or sensor samples.
- **Run-Length Encoding (`rle`):** Compresses repeated quaternary sequences into `[quat_u8, count]` pairs via `rle_encode` and `rle_decode`.
- **Framed IoT Packets (`QuatFrame<const MAX_BYTES: usize>`):** Encodes and decodes `[quat_count, packed_payload..., crc8]` frames with `CRC-8` (`0x07`) integrity checking.
- **ALU & Multiplexers (`Quat`):** `mux2`, `mux4`, ALU operations (`saturating_add`, `wrapping_sub_quat`, `min_quat`, `max_quat`), and operator traits (`&`, `|`, `^`, `!`).
- **Extra `QuatBuffer` Ergonomics:** `push_slice`, `Index`, `FromIterator`, and `Extend`.
- **Streaming & Watermarks (`QuatRingBuffer`):** `push_stream`, `drain_into`, `peek_at`, low/high watermarks, and `StreamStats` / `push_overwrite_tracked`.
- **Delta Compression:** `delta_encode` and `delta_decode` alongside RLE compression.
- **v1 Framing, Delimiting & Reassembly:** v1 frames (version, flags, sequence number, CRC-16), `0x7E`/`0x7D` byte-stuffed framing (`encode_delimited`, `decode_delimited`), and fragment reassembly (`FrameReassembler`).

## Licensing

This project is dual-licensed under:

1. **GNU Affero General Public License v3.0 (AGPL-3.0)** for open-source use.
2. **Commercial License** for proprietary/commercial applications.

### Commercial License
If you wish to use `quat_iot` in closed-source software, proprietary products, or environments where AGPL-3.0 compliance is not feasible (e.g., embedding DLLs/shared libraries without disclosing host source code), a commercial license is required.

For commercial licensing inquiries, please contact: `strahinjastojanovic826@gmail.com`

## Examples

All examples live under `examples/` and can be executed directly with Cargo using `--example <name>`.

### 1. Quaternary Logic, ALU & Compact Buffer (`sensor_alu_logic`)

Demonstrates 2-bit quaternary values (`0..=3`), bitwise operators (`&`, `|`, `^`, `!`), multiplexers (`mux2`, `mux4`), ALU operations (`saturating_add`, `wrapping_sub_quat`, `min_quat`, `max_quat`), `QuatBuffer` construction (`FromIterator`, `Extend`, `Index`), in-place transformations (`map_in_place`), and 75% memory savings compared to 1 byte per quaternary element (up to 8 quats packed into 2 bytes).

```powershell
cargo run --example sensor_alu_logic
```

Sample output:

```text
=== Example 1: Quaternary Logic, ALU & Compact Buffer ===
Operands: a = Three (3), b = One (1)
Bitwise AND (a & b): One (1)
Bitwise OR  (a | b): Three (3)
Bitwise XOR (a ^ b): Two (2)
Bitwise NOT (!b)     : Two (2)
mux2(sel=Two, a=Zero, b=Three) -> Three
mux4(sel=One, [0, 1, 2, 3])   -> One
ALU op 0 (saturating add Two + Two) -> Three
ALU op 1 (wrapping sub One - Two)   -> Three
ALU op 2 (min Two, One)            -> One
ALU op 3 (max Two, One)            -> Two
Buffer initialized via FromIterator + Extend: len = 6, packed_bytes = 2, byte_cap = 2
Indexed access: buf[0] = Zero, buf[3] = Three, buf[5] = One
After saturating_add(One) in-place: len = 6, buf[0] = One, buf[3] = Three
```

### 2. Ring Buffer Streaming, Watermarks & Compression (`ring_stream_delta`)

Demonstrates streaming into a fixed-capacity `QuatRingBuffer`, peeking by offset, watermark threshold checks (`high` and `low`), tracked overwrite pushes (`StreamStats`), draining into a fixed stack slice, and roundtrip encoding/decoding with both delta encoding and RLE compression.

```powershell
cargo run --example ring_stream_delta
```

Sample output:

```text
=== Example 2: Ring Buffer Streaming, Watermarks & Compression ===
Pushed stream chunk: accepted = 6/6, current len = 6, capacity = 8
Above high watermark (5)? true
Peek head offset 0 = One, offset 4 = Three
After push_overwrite_tracked(Zero): evicted = None, stats = StreamStats { pushed: 1, popped: 0, overwritten: 0, high_watermark_hits: 1 }
Drained 4 samples into fixed array: [One, One, Two, Two], remaining len = 3
Below low watermark (2)? false
Delta encode/decode: input_len = 8, delta_len = 8, exact_roundtrip = true
RLE encode/decode: raw_quats = 8, rle_wire_bytes = 6, exact_roundtrip = true
```

### 3. Frame v1, Delimited Wire Transport & Reassembly (`wire_frame_uart`)

Demonstrates encoding a `QuatBuffer` into a v1 wire frame (version, flags, sequence number, packed quaternary payload, and CRC-16), wrapping/unwrapping frames with `0x7E` delimiters and `0x7D` byte stuffing for serial/UART links, splitting and reassembling fragments with `FrameReassembler`, and validating the decoded frame and sequence number.

```powershell
cargo run --example wire_frame_uart
```

Sample output:

```text
=== Example 3: Frame v1, Delimited Wire Transport & Reassembly ===
Encoded v1 frame: quats = 6, frame_len = 9 bytes, raw_frame = [01, 00, 00, 2A, 06, E4, 09, E9, B5]
Delimited stream: total_len = 11 bytes, wire = [7E, 01, 00, 00, 2A, 06, E4, 09, E9, B5, 7E]
Unwrapped delimited frame: unwrapped_len = 9 bytes, consumed_input = 11 bytes
Fragment 0 (is_last = false) result -> completed? false
Fragment 1 (is_last = true) result -> completed = true, reassembled_len = 9 bytes
Decoded v1 frame: version = 1, flags = 0, seq = 42, quat_count = 6, payload_matches = true
```

# Benchmark Results (`quat_iot`)

Captured in debug mode (`unoptimized + debuginfo`), with all 12 tests passing in `0.11s`[cite: 3].

| Benchmark | Iterations | Total Time | Time / Op | Throughput (~ops/s) | Workload / Notes |
| --- | ---: | ---: | ---: | ---: | --- |
| `01_quat_basic_conversion` | 10,000 | 405,200 ns | 40 ns/op | 24,679,170 | 4 conversions/iter |
| `02_quat_bits_and_errors` | 10,000 | 1,150,000 ns | 115 ns/op | 8,695,652 | bits + invalid checks |
| `03_quat_bitwise_logic` | 25,000 | 2,229,900 ns | 89 ns/op | 11,211,265 | AND/OR/XOR/NOT |
| `04_buffer_push_get_pack` | 25,000 | 468,0900 ns | 187 ns/op | 5,340,853 | 4 quats in 1 byte |
| `13_quat_ops_and_alu` | 25,000 | 8,658,900 ns | 346 ns/op | 2,887,202 | ops + mux + ALU |
| `05_buffer_set_pop_map` | 25,000 | 12,045,000 ns | 481 ns/op | 2,075,550 | mutate + pop + map |
| `14_buffer_index_collect_packed` | 25,000 | 13,372,400 ns | 534 ns/op | 1,869,522 | Index + FromIterator + Extend + packed |
| `07_ring_fifo_overwrite` | 50,000 | 15,992,400 ns | 319 ns/op | 3,126,485 | push/pop/overwrite |
| `06_buffer_iter_raw_bytes` | 50,000 | 23,193,800 ns | 463 ns/op | 2,155,748 | iter + raw roundtrip |
| `10_medium_telemetry_stress` | 320,000 | 29,925,600 ns | 93 ns/op | 10,693,185 | 5k frames x 64 quats |
| `15_ring_stream_wm_and_delta` | 25,000 | 27,936,800 ns | 1,117 ns/op | 894,877 | ring stream + watermarks + delta RLE |
| `08_rle_encode_decode` | 50,000 | 47,804,000 ns | 956 ns/op | 1,045,937 | 10-quat RLE roundtrip |
| `11_high_ring_rle_stream` | 250,000 | 47,950,100 ns | 191 ns/op | 5,213,753 | 250k quats ring + RLE |
| `16_frame_v1_delimited_reasm` | 25,000 | 43,739,900 ns | 1,749 ns/op | 571,560 | v1 frame + escape framing + reassembly |
| `09_frame_crc_roundtrip` | 75,000 | 69,808,200 ns | 930 ns/op | 10,743,72 | encode/decode + CRC err |
| `12_max_stress_iot_pipeline` | 1,000,000 | 136,337,800 ns | 136 ns/op | 7,334,723 | 1M quats (250kB raw -> 62.5kB packed) |
[cite: 5]

# With release:

| Benchmark | Iterations | Total Time | Time / Op | Throughput (~ops/s) | Workload / Notes |
| --- | ---: | ---: | ---: | ---: | --- |
| `01_quat_basic_conversion` | 10,000 | 100 ns | 0 ns/op | ~100000000000 | 4 conversions/iter |
| `03_quat_bitwise_logic` | 25,000 | 100 ns | 0 ns/op | ~250000000000 | AND/OR/XOR/NOT |
| `02_quat_bits_and_errors` | 10,000 | 0 ns | 0 ns/op | ~0 | bits + invalid checks |
| `06_buffer_iter_raw_bytes` | 50,000 | 100 ns | 0 ns/op | ~500000000000 | iter + raw roundtrip |
| `07_ring_fifo_overwrite` | 50,000 | 100 ns | 0 ns/op | ~500000000000 | push/pop/overwrite |
| `05_buffer_set_pop_map` | 25,000 | 160,200 ns | 6 ns/op | ~156054931 | mutate + pop + map |
| `04_buffer_push_get_pack` | 25,000 | 0 ns | 0 ns/op | ~0 | 4 quats in 1 byte |
| `13_quat_ops_and_alu` | 25,000 | 100 ns | 0 ns/op | ~250000000000 | ops + mux + ALU |
| `10_medium_telemetry_stress` | 320,000 | 845,400 ns | 2 ns/op | ~378519044 | 5k frames x 64 quats |
| `14_buffer_index_collect_packed` | 25,000 | 0 ns | 0 ns/op | ~0 | Index + FromIterator + Extend + packed |
| `09_frame_crc_roundtrip` | 75,000 | 969,900 ns | 12 ns/op | ~77327559 | encode/decode + CRC err |
| `15_ring_stream_wm_and_delta` | 25,000 | 614,500 ns | 24 ns/op | ~40683482 | ring stream + watermarks + delta RLE |
| `08_rle_encode_decode` | 50,000 | 2,867,700 ns | 57 ns/op | ~17435575 | 10-quat RLE roundtrip |
| `11_high_ring_rle_stream` | 250,000 | 2,703,400 ns | 10 ns/op | ~92476141 | 250k quats ring + RLE |
| `16_frame_v1_delimited_reasm` | 25,000 | 1,361,800 ns | 54 ns/op | ~18358055 | v1 frame + escape framing + reassembly |
| `12_max_stress_iot_pipeline` | 1,000,000 | 5,690,900 ns | 5 ns/op | ~175719130 | 1M quats (250kB raw -> 62.5kB packed) |[cite: 6]

### Project Structure

```text
quat_iot/
├── Cargo.toml
├── README.md
├── src/
│   ├── lib.rs
│   ├── error.rs
│   ├── quat.rs
│   ├── buffer.rs
│   ├── ring.rs
│   ├── rle.rs
│   └── frame.rs
├── examples/
│   ├── sensor_alu_logic.rs
│   ├── ring_stream_delta.rs
│   └── wire_frame_uart.rs
└── tests/
    └── proptest_wire_codec.rs
```

* `Cargo.toml` — Crate manifest (`no_std` library, examples, and `[dev-dependencies]` including `proptest`).
* `README.md` — Project overview, features, licensing, examples, benchmarks, project structure, and usage guide.
* `src/lib.rs` — Crate root (`#![no_std]`), public module declarations/re-exports, and unit/stress benchmark suite.
* `src/error.rs` — Library error types (`Error` / `Result`) for buffer capacity, invalid values, framing, checksums, and codec operations.
* `src/quat.rs` — 2-bit quaternary type (`Quat`, `0..=3`), bit/byte conversions, bitwise operators (`&`, `|`, `^`, `!`), multiplexers (`mux2`, `mux4`), and ALU operations.
* `src/buffer.rs` — Fixed-capacity packed buffer (`QuatBuffer<const MAX_BYTES: usize>`) packing 4 quats per byte (75% memory savings), indexing, iterators, and in-place mapping.
* `src/ring.rs` — Fixed-capacity FIFO ring buffer (`QuatRingBuffer<const MAX_BYTES: usize>`) for streaming, `peek_at`, `drain_into`, low/high watermarks, and `StreamStats` overwrite tracking.
* `src/rle.rs` — Run-length encoding/decoding (`rle_encode`, `rle_decode`) and delta encoding/decoding (`delta_encode`, `delta_decode`) for quaternary streams.
* `src/frame.rs` — v1 frame encoding/decoding (`QuatFrame`), CRC checks, `0x7E`/`0x7D` byte-stuffed delimiting, and multi-fragment reassembly (`FrameReassembler`).
* `examples/sensor_alu_logic.rs` — Example showing `Quat` bitwise logic, multiplexers, ALU operations, and `QuatBuffer` packing.
* `examples/ring_stream_delta.rs` — Example showing `QuatRingBuffer` streaming, watermarks, `StreamStats`, delta encoding, and RLE compression.
* `examples/wire_frame_uart.rs` — Example showing v1 framing, `0x7E`/`0x7D` delimiting, fragment reassembly, and decoding.
* `tests/proptest_wire_codec.rs` — Property-based tests (`proptest`) verifying roundtrip invariants and non-panicking behavior on arbitrary byte inputs.

## Memory Savings Example

- **1 byte per quat (`[u8; 4]`):** 4 quats = `4 bytes` (32 bits total, 24 bits wasted).
- **Packed quaternary (`QuatBuffer<1>`):** 4 quats = `1 byte` (8 bits total) — **75% memory reduction**.

## Usage Example

```rust
use quat_iot::{
    delta_decode, delta_encode, rle_decode, rle_encode,
    Quat, QuatBuffer, QuatFrame, QuatRingBuffer, FRAME_FLAG_NONE,
};

fn main() {
    // 1. Pack quats into a compact buffer (4 bytes -> up to 16 quats)
    let mut buf: QuatBuffer<4> = QuatBuffer::new();
    buf.push_slice(&[Quat::Zero, Quat::One, Quat::Two, Quat::Three, Quat::Three])
        .unwrap();

    // Access raw packed bytes for UART, SPI, I2C, radio, or flash
    let packed_bytes: &[u8] = buf.as_bytes();
    assert_eq!(packed_bytes.len(), 2);

    // 2. Ring buffer for streaming values
    let mut ring: QuatRingBuffer<2> = QuatRingBuffer::new();
    ring.push(Quat::One).unwrap();
    ring.push(Quat::Two).unwrap();
    assert_eq!(ring.pop().unwrap(), Quat::One);

    // 3. Run-length & delta encoding
    let mut rle_out = [0u8; 16];
    let rle_len = rle_encode(&buf, &mut rle_out).unwrap();
    let decoded_rle = rle_decode::<4>(&rle_out[..rle_len]).unwrap();
    assert_eq!(decoded_rle, buf);

    let delta_enc = delta_encode(&buf).unwrap();
    let decoded_delta = delta_decode::<4>(&delta_enc).unwrap();
    assert_eq!(decoded_delta, buf);

    // 4. Encode and decode a v1 frame
    let framer = QuatFrame::<4>;
    let mut wire = [0u8; 32];
    let frame_len = framer
        .encode_v1(&buf, FRAME_FLAG_NONE, 1, &mut wire)
        .unwrap();
    let (_meta, received) = framer.decode_v1(&wire[..frame_len], Some(1)).unwrap();
    assert_eq!(received, buf);
}
```

## Running Tests & Benchmarks

Run all unit tests and print inline benchmark metrics (`ns/op` and `ops/s`):

```bash
cargo test 
```

```bash
cargo test -- --nocapture
```

For representative timing measurements, run in release mode:

```bash
cargo test --release -- --nocapture
```

## Note on Frame Capacity

`QuatFrame` encodes the number of quats in a single `u8` header byte (`0..=255` quats per frame), so keep framed payloads at or below `255` quats (`<= 63` full packed bytes / `252` quats on a `4`-quat boundary).