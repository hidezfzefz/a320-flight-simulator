//! Builds the C++ flight-model static library with CMake and links it.
//! Uses only std; no build-dependencies required.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let cpp_dir = manifest.join("../../cpp");
    let build_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR")).join("cpp_build");

    println!("cargo:rerun-if-changed={}", cpp_dir.display());

    std::fs::create_dir_all(&build_dir).expect("create cpp build dir");

    let configure = Command::new("cmake")
        .arg("-S").arg(&cpp_dir)
        .arg("-B").arg(&build_dir)
        .arg("-DCMAKE_BUILD_TYPE=Release")
        .status()
        .expect("failed to invoke cmake (is CMake installed?)");
    assert!(configure.success(), "cmake configure failed");

    let build = Command::new("cmake")
        .arg("--build").arg(&build_dir)
        .arg("--config").arg("Release")
        .arg("-j").arg("4")
        .status()
        .expect("failed to invoke cmake --build");
    assert!(build.success(), "cmake build failed");

    println!("cargo:rustc-link-search=native={}", build_dir.display());
    println!("cargo:rustc-link-lib=static=a320_physics");
    println!("cargo:rustc-link-lib=stdc++");
}
