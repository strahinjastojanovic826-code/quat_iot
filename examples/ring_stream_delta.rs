use quat_iot::buffer::QuatBuffer;
use quat_iot::quat::Quat;
use quat_iot::ring::{QuatRingBuffer, StreamStats, WatermarkConfig};
use quat_iot::rle::{delta_decode, delta_encode, rle_decode, rle_encode};

fn main() {
    println!("=== Example 2: Ring Buffer Streaming, Watermarks & Compression ===");

    // QuatRingBuffer<2> backs up to 8 quaternary samples in 2 bytes.
    let mut ring: QuatRingBuffer<2> = QuatRingBuffer::new();
    let mut stats = StreamStats::default();
    let wm = WatermarkConfig { low: 2, high: 5 };

    let incoming_samples = [
        Quat::One,
        Quat::One,
        Quat::Two,
        Quat::Two,
        Quat::Three,
        Quat::Three,
    ];

    let accepted = ring.push_stream(&incoming_samples);
    println!(
        "Pushed stream chunk: accepted = {}/{}, current len = {}, capacity = {}",
        accepted,
        incoming_samples.len(),
        ring.len(),
        ring.capacity()
    );
    println!("Above high watermark ({})? {}", wm.high, ring.is_above_high_watermark(wm));
    println!(
        "Peek head offset 0 = {:?}, offset 4 = {:?}",
        ring.peek_at(0).unwrap(),
        ring.peek_at(4).unwrap()
    );

    // Push one more sample with overwrite tracking when full or near capacity.
    let evicted = ring
        .push_overwrite_tracked(Quat::Zero, Some(wm), &mut stats)
        .expect("push_overwrite_tracked should succeed");
    println!(
        "After push_overwrite_tracked(Zero): evicted = {:?}, stats = {:?}",
        evicted, stats
    );

    // Drain up to 4 samples into a fixed stack array.
    let mut out_chunk = [Quat::Zero; 4];
    let popped_count = ring.drain_into(&mut out_chunk);
    println!(
        "Drained {} samples into fixed array: {:?}, remaining len = {}",
        popped_count,
        &out_chunk[..popped_count],
        ring.len()
    );
    println!("Below low watermark ({})? {}", wm.low, ring.is_below_low_watermark(wm));

    // Delta encoding + RLE roundtrip on a telemetry buffer.
    let mut telemetry: QuatBuffer<8> = QuatBuffer::new();
    telemetry
        .push_slice(&[
            Quat::One,
            Quat::One,
            Quat::One,
            Quat::Two,
            Quat::Two,
            Quat::Zero,
            Quat::Zero,
            Quat::Zero,
        ])
        .expect("push_slice should succeed");

    let delta_enc = delta_encode(&telemetry).expect("delta_encode should succeed");
    let delta_dec = delta_decode(&delta_enc).expect("delta_decode should succeed");
    println!(
        "Delta encode/decode: input_len = {}, delta_len = {}, exact_roundtrip = {}",
        telemetry.len(),
        delta_enc.len(),
        delta_dec == telemetry
    );

    let mut rle_wire = [0u8; 32];
    let rle_bytes = rle_encode(&telemetry, &mut rle_wire).expect("rle_encode should succeed");
    let rle_restored = rle_decode::<8>(&rle_wire[..rle_bytes]).expect("rle_decode should succeed");
    println!(
        "RLE encode/decode: raw_quats = {}, rle_wire_bytes = {}, exact_roundtrip = {}",
        telemetry.len(),
        rle_bytes,
        rle_restored == telemetry
    );
}