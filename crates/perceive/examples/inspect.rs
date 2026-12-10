//! Prints an ONNX model's inputs, outputs and metadata.
use ort::session::Session;

fn main() -> anyhow::Result<()> {
    let path = std::env::args()
        .nth(1)
        .expect("usage: inspect <model.onnx>");
    let env = ort::init().build()?;
    let session = Session::builder(&env)?.commit_from_file(&path)?;
    for i in session.inputs() {
        println!("in  {} {:?}", i.name(), i.dtype());
    }
    for o in session.outputs() {
        println!("out {} {:?}", o.name(), o.dtype());
    }
    let meta = session.metadata()?;
    for k in meta.custom_keys()? {
        let v = meta.custom(&k).unwrap_or_default();
        println!("meta {k} = {}", &v[..v.len().min(4000)]);
    }
    Ok(())
}
