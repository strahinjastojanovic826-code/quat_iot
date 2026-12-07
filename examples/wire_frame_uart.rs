use quat_iot::buffer::QuatBuffer;
use quat_iot::frame::{
    decode_delimited, encode_delimited, FrameReassembler, QuatFrame, FRAME_FLAG_NONE,
};
use quat_iot::quat::Quat;

fn main() {
    println!("=== Example 3: Frame v1, Delimited Wire Transport & Reassembly ===");

    let mut payload: QuatBuffer<8> = QuatBuffer::new();
    payload
        .push_slice(&[
            Quat::Zero,
            Quat::One,
            Quat::Two,
            Quat::Three,
            Quat::One,
            Quat::Two,
        ])
        .expect("payload push_slice should succeed");

    let framer = QuatFrame::<8>;
    let seq: u16 = 42;
    let mut framed_bytes = [0u8; 32];
    let frame_len = framer
        .encode_v1(&payload, FRAME_FLAG_NONE, seq, &mut framed_bytes)
        .expect("encode_v1 should succeed");

    println!(
        "Encoded v1 frame: quats = {}, frame_len = {} bytes, raw_frame = {:02X?}",
        payload.len(),
        frame_len,
        &framed_bytes[..frame_len]
    );

    // Wrap frame with 0x7E delimiters and 0x7D byte stuffing for serial/UART links.
    let mut delimited_wire = [0u8; 64];
    let delim_len =
        encode_delimited(&framed_bytes[..frame_len], &mut delimited_wire).expect("encode_delimited should succeed");
    println!(
        "Delimited stream: total_len = {} bytes, wire = {:02X?}",
        delim_len,
        &delimited_wire[..delim_len]
    );

    // Decode delimited frame back to v1 frame bytes.
    let mut unwrapped_frame = [0u8; 32];
    let (unwrapped_len, consumed) =
        decode_delimited(&delimited_wire[..delim_len], &mut unwrapped_frame)
            .expect("decode_delimited should succeed");
    println!(
        "Unwrapped delimited frame: unwrapped_len = {} bytes, consumed_input = {} bytes",
        unwrapped_len, consumed
    );

    // Simulate multi-fragment reception via FrameReassembler.
    let mut reassembler: FrameReassembler<32> = FrameReassembler::new();
    let split_at = unwrapped_len / 2;

    let part0 = reassembler
        .push_fragment(0, false, &unwrapped_frame[..split_at])
        .expect("fragment 0 should succeed");
    println!("Fragment 0 (is_last = false) result -> completed? {}", part0.is_some());

    let part1 = reassembler
        .push_fragment(1, true, &unwrapped_frame[split_at..unwrapped_len])
        .expect("fragment 1 should succeed");
    let reassembled = part1.expect("final fragment should yield reassembled frame");
    println!(
        "Fragment 1 (is_last = true) result -> completed = true, reassembled_len = {} bytes",
        reassembled.len()
    );

    // Decode v1 frame and verify sequence + CRC-16 + payload.
    let (meta, decoded_payload) = framer
        .decode_v1(reassembled, Some(seq))
        .expect("decode_v1 should succeed");
    println!(
        "Decoded v1 frame: version = {}, flags = {}, seq = {}, quat_count = {}, payload_matches = {}",
        meta.version,
        meta.flags,
        meta.seq,
        meta.quat_count,
        decoded_payload == payload
    );
}