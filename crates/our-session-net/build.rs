//! Compile the sole cross-process Protobuf wire contract (`proto/our_protocol.proto`)
//! into strongly-typed Rust structs via `prost-build`.

use std::path::PathBuf;

fn main() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let proto_dir = manifest_dir
        .parent()
        .and_then(|p| p.parent())
        .expect("our-session-net sits at crates/our-session-net")
        .join("proto");
    let proto_file = proto_dir.join("our_protocol.proto");

    println!("cargo:rerun-if-changed={}", proto_file.display());
    println!("cargo:rerun-if-changed={}", proto_dir.display());

    let mut config = prost_build::Config::new();
    config
        .compile_protos(&[&proto_file], &[&proto_dir])
        .expect("failed to compile proto/our_protocol.proto via protoc");
}
