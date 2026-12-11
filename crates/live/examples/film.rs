//! A film through the quick model, as raw pictures (RGBA, 1024x576) from
//! standard input to standard output:
//! `ffmpeg -i in.mp4 -s 1024x576 -f rawvideo -pix_fmt rgba - |
//!  cargo run --release -p tdash-live --example film <quick.onnx> |
//!  ffmpeg -f rawvideo -pix_fmt rgba -s 1024x576 -r 24 -i - out.mp4`

use std::io::{ErrorKind, Read, Write};

fn main() -> anyhow::Result<()> {
    let file = std::env::args().nth(1).expect("the model file");
    let mut quick = tdash_live::Quick::load(file.as_ref())?;
    let mut picture = vec![0; tdash_live::WIDTH * tdash_live::HEIGHT * 4];
    let (mut from, mut to) = (std::io::stdin().lock(), std::io::stdout().lock());
    loop {
        match from.read_exact(&mut picture) {
            Err(e) if e.kind() == ErrorKind::UnexpectedEof => return Ok(()),
            r => r?,
        }
        quick.run(&mut picture)?;
        to.write_all(&picture)?;
    }
}
