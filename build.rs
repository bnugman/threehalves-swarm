use std::env;
use std::path::PathBuf;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let out_dir = PathBuf::from(env::var("OUT_DIR")?);
    let proto_dir = env::current_dir()?.join("proto");

    println!("cargo:rerun-if-changed={}", proto_dir.join("foxglove").display());

    prost_build::Config::new()
        .file_descriptor_set_path(out_dir.join("foxglove_descriptor.bin"))
        .compile_protos(
            &[
                proto_dir.join("foxglove/Vector3.proto"),
                proto_dir.join("foxglove/Quaternion.proto"),
                proto_dir.join("foxglove/FrameTransform.proto"),
                proto_dir.join("foxglove/FrameTransforms.proto"),
            ],
            &[proto_dir],
        )?;

    Ok(())
}
