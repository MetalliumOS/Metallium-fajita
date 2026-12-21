fn main() {
    let dir = std::env::var("CARGO_MANIFEST_DIR").unwrap();
    println!("cargo:rustc-link-arg=-T{dir}/link.ld");
    for a in ["-pie", "--no-dynamic-linker", "-znorelro"] {
        println!("cargo:rustc-link-arg={a}");
    }
    println!("cargo:rerun-if-changed=link.ld");
    for v in [
        "METALLIUM_SCREEN",
        "FAJITA_GPU3D",
        "FAJITA_GPU3D_RECT",
        "FAJITA_GPU3D_BLEND",
        "FAJITA_GPU3D_TRI",
        "FAJITA_GPU3D_BLIT",
        "FAJITA_GPU3D_DISPLAY",
        "FAJITA_MODEM",
        "FAJITA_CAMERA",
        "FAJITA_CAMERA_PROBE", "FAJITA_CAMERA_LANES", "FAJITA_CAMERA_CPHY", "FAJITA_CAMERA_SENSOR", "FAJITA_CAMERA_BARS", "FAJITA_CAMERA_SLOW", "FAJITA_CAMERA_SMMU_SETUP", "FAJITA_CAMERA_CAPTURE", "FAJITA_CAMERA_FORCE", "FAJITA_CAMERA_FRAMES",
        "FAJITA_MODEM_LOAD",
        "FAJITA_MODEM_SSR",
        "FAJITA_MODEM_EARLY",
        "FAJITA_MODEM_RMTFS",
        "FAJITA_MODEM_HEAD",
        "FAJITA_MODEM_SMP2P",
        "FAJITA_MODEM_GLINKPRE",
        "FAJITA_MODEM_GLINK",
        "FAJITA_MODEM_QMP",
        "FAJITA_MODEM_PAYLOAD",
        "FAJITA_MODEM_EXP",
        "FAJITA_MODEM_REPEAT",
        "FAJITA_MODEM_MBALOG",
        "FAJITA_IPA_START", "FAJITA_IPA_HW", "FAJITA_IPA_SETUP", "FAJITA_WDS", "FAJITA_WLAN", "FAJITA_UFS", "FAJITA_RAM_DATA", "FAJITA_UFS_SURVEY", "FAJITA_UFS_MARK", "FAJITA_UFS_WIPE",
    ] {
        println!("cargo:rerun-if-env-changed={v}");
        if let Ok(val) = std::env::var(v) {
            println!("cargo:rustc-env={v}={val}");
        }
    }
}
