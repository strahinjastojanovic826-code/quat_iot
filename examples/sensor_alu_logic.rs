use quat_iot::buffer::QuatBuffer;
use quat_iot::quat::Quat;

fn main() {
    println!("=== Example 1: Quaternary Logic, ALU & Compact Buffer ===");

    // Quaternary logic & ALU demonstrations over 2-bit states (0..=3).
    let a = Quat::Three;
    let b = Quat::One;

    println!("Operands: a = {:?} ({}), b = {:?} ({})", a, a.as_u8(), b, b.as_u8());
    println!("Bitwise AND (a & b): {:?} ({})", a & b, (a & b).as_u8());
    println!("Bitwise OR  (a | b): {:?} ({})", a | b, (a | b).as_u8());
    println!("Bitwise XOR (a ^ b): {:?} ({})", a ^ b, (a ^ b).as_u8());
    println!("Bitwise NOT (!b)     : {:?} ({})", !b, (!b).as_u8());

    let mux2_res = Quat::mux2(Quat::Two, Quat::Zero, Quat::Three);
    let mux4_res = Quat::mux4(Quat::One, Quat::Zero, Quat::One, Quat::Two, Quat::Three);
    println!("mux2(sel=Two, a=Zero, b=Three) -> {:?}", mux2_res);
    println!("mux4(sel=One, [0, 1, 2, 3])   -> {:?}", mux4_res);

    println!(
        "ALU op 0 (saturating add Two + Two) -> {:?}",
        Quat::alu_op(0, Quat::Two, Quat::Two)
    );
    println!(
        "ALU op 1 (wrapping sub One - Two)   -> {:?}",
        Quat::alu_op(1, Quat::One, Quat::Two)
    );
    println!(
        "ALU op 2 (min Two, One)            -> {:?}",
        Quat::alu_op(2, Quat::Two, Quat::One)
    );
    println!(
        "ALU op 3 (max Two, One)            -> {:?}",
        Quat::alu_op(3, Quat::Two, Quat::One)
    );

    // Build a QuatBuffer<2> (up to 8 quats in 2 backing bytes) via FromIterator and Extend.
    let initial = [Quat::Zero, Quat::One, Quat::Two, Quat::Three];
    let mut buf: QuatBuffer<2> = initial.iter().copied().collect();
    buf.extend([Quat::Two, Quat::One]);

    println!(
        "Buffer initialized via FromIterator + Extend: len = {}, packed_bytes = {}, byte_cap = {}",
        buf.len(),
        buf.as_bytes().len(),
        buf.byte_capacity()
    );
    println!("Indexed access: buf[0] = {:?}, buf[3] = {:?}, buf[5] = {:?}", buf[0], buf[3], buf[5]);

    // Transform all stored quats in-place using saturating_add with One.
    buf.map_in_place(|q| q.saturating_add(Quat::One))
        .expect("in-place transform should succeed");
    println!("After saturating_add(One) in-place: len = {}, buf[0] = {:?}, buf[3] = {:?}", buf.len(), buf[0], buf[3]);
}