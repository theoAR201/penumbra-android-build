/*
    SPDX-License-Identifier: AGPL-3.0-or-later
    SPDX-FileCopyrightText: 2025-2026 Shomy
*/

fn main() {
    println!("cargo:rerun-if-changed=src/bridge.c");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("android") {
        cc::Build::new()
            .file("src/bridge.c")
            .warnings(true)
            .compile("penumbra_jni_bridge");
        // Keeps the JNI entry points in the cdylib: nothing in Rust references
        // them, so the linker would otherwise drop bridge.o from the archive.
        println!(
            "cargo:rustc-link-arg=-Wl,--undefined=Java_io_github_theoar201_liontool_backend_nonroot_PenumbraNative_setCallbacks"
        );
        println!("cargo:rustc-link-lib=log");
    }
}
