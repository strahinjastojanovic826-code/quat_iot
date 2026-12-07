use proptest::prelude::*;
use quat_iot::buffer::QuatBuffer;
use quat_iot::frame::{
    decode_delimited, encode_delimited, QuatFrame, FRAME_FLAG_NONE,
};
use quat_iot::quat::Quat;
use quat_iot::rle::{delta_decode, delta_encode, rle_decode, rle_encode};

fn arb_quat() -> impl Strategy<Value = Quat> {
    (0u8..=3).prop_map(|v| Quat::from_u8(v).expect("valid quat in 0..=3"))
}

proptest! {
    #[test]
    fn prop_buffer_delta_and_rle_roundtrip(
        quats in prop::collection::vec(arb_quat(), 0..=64)
    ) {
        let mut buf: QuatBuffer<16> = QuatBuffer::new();
        for q in &quats {
            buf.push(*q).unwrap();
        }

        prop_assert_eq!(buf.len(), quats.len());
        prop_assert_eq!(buf.as_bytes().len(), quats.len().div_ceil(4));

        let delta_enc = delta_encode(&buf).unwrap();
        let delta_dec = delta_decode::<16>(&delta_enc).unwrap();
        prop_assert_eq!(&delta_dec, &buf);

        let mut rle_wire = [0u8; 256];
        let rle_len = rle_encode(&buf, &mut rle_wire).unwrap();
        let rle_dec = rle_decode::<16>(&rle_wire[..rle_len]).unwrap();
        prop_assert_eq!(&rle_dec, &buf);
    }

    #[test]
    fn prop_frame_v1_and_delimited_roundtrip(
        quats in prop::collection::vec(arb_quat(), 0..=64),
        seq in any::<u16>(),
    ) {
        let mut tx: QuatBuffer<16> = QuatBuffer::new();
        for q in &quats {
            tx.push(*q).unwrap();
        }

        let framer = QuatFrame::<16>;
        let mut wire = [0u8; 64];
        let frame_len = framer
            .encode_v1(&tx, FRAME_FLAG_NONE, seq, &mut wire)
            .unwrap();

        let mut delim = [0u8; 160];
        let delim_len = encode_delimited(&wire[..frame_len], &mut delim).unwrap();

        let mut unwrapped = [0u8; 64];
        let (unwrapped_len, consumed) =
            decode_delimited(&delim[..delim_len], &mut unwrapped).unwrap();
        prop_assert_eq!(consumed, delim_len);

        let (meta, rx) = framer
            .decode_v1(&unwrapped[..unwrapped_len], Some(seq))
            .unwrap();
        prop_assert_eq!(meta.seq, seq);
        prop_assert_eq!(meta.quat_count, quats.len());
        prop_assert_eq!(&rx, &tx);
    }

    #[test]
    fn prop_arbitrary_bytes_never_panic(
        raw_bytes in prop::collection::vec(any::<u8>(), 0..=128)
    ) {
        let framer = QuatFrame::<16>;
        let mut unwrapped = [0u8; 128];
        if let Ok((dec_len, _)) = decode_delimited(&raw_bytes, &mut unwrapped) {
            let _ = framer.decode_v1(&unwrapped[..dec_len], None);
        }

        let _ = framer.decode_v1(&raw_bytes, None);
        let _ = rle_decode::<16>(&raw_bytes);

        let mut raw_qbuf: QuatBuffer<32> = QuatBuffer::new();
        for b in raw_bytes {
            if let Ok(q) = Quat::from_u8(b & 0b11) {
                if raw_qbuf.push(q).is_err() {
                    break;
                }
            }
        }
        let _ = delta_decode::<32>(&raw_qbuf);
    }
}