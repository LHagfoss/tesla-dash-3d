//! How long the quick model takes: `cargo run --release -p tdash-live
//! --example time <quick.onnx>` (TDASH_UNITS: ane, all; else the GPU).

use std::time::Instant;

fn main() -> anyhow::Result<()> {
    let file = std::env::args().nth(1).expect("the model file");
    let begun = Instant::now();
    let mut quick = tdash_live::Quick::load(file.as_ref())?;
    println!("loaded in {:.1?}", begun.elapsed());
    let mut picture: Vec<u8> = (0..tdash_live::WIDTH * tdash_live::HEIGHT * 4)
        .map(|i| (i * 7 % 251) as u8)
        .collect();
    quick.run(&mut picture)?;
    let mut took: Vec<_> = (0..40)
        .map(|_| {
            let begun = Instant::now();
            quick.run(&mut picture).map(|()| begun.elapsed())
        })
        .collect::<Result<_, _>>()?;
    took.sort();
    println!("{:.1?} a picture, {:.1?} at worst", took[20], took[39]);
    Ok(())
}
