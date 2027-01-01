use std::env;
use std::fs::{self, File};
use std::io::Write;
use std::path::PathBuf;

fn main() {
    let out = &PathBuf::from(env::var_os("OUT_DIR").unwrap());
    File::create(out.join("memory.x"))
        .unwrap()
        .write_all(include_bytes!("memory.x"))
        .unwrap();

    // Convert nvram_rp2040.txt into CYW43 binary NVRAM format:
    // null-terminated key=value strings, double-null terminated, 4-byte padded.
    let txt = fs::read_to_string("firmware/nvram_rp2040.txt").unwrap();
    let mut nvram = Vec::new();
    for line in txt.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        nvram.extend_from_slice(line.as_bytes());
        nvram.push(0);
    }
    nvram.push(0);
    while nvram.len() % 4 != 0 {
        nvram.push(0);
    }
    fs::write(out.join("nvram.bin"), nvram).unwrap();

    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=firmware/nvram_rp2040.txt");
    println!("cargo:rerun-if-env-changed=WIFI_SSID");
    println!("cargo:rerun-if-env-changed=WIFI_PASSWORD");
}
