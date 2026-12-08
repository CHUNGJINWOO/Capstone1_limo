//! 빌드 스크립트: 검증된 C 구현 `rvl.c`(limo_depth_codec 패키지의 원본 1개)를 정적 라이브러리로 컴파일해 링크한다.
//! 외부 `cc` crate 없이 시스템 gcc와 ar를 직접 호출한다(crates.io 다운로드 없이 빌드되게).
//! 원본을 복사하지 않으므로 C 코드 수정은 한 곳에서만 일어난다(중복 유지보수 방지).
use std::{env, path::PathBuf, process::Command};

fn main() {
    let src = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("manifest dir"))
        .join("../../../capstone_ws/src/limo_depth_codec/src/rvl.c");
    let out = PathBuf::from(env::var("OUT_DIR").expect("out dir"));
    let obj = out.join("rvl.o");
    let ok = Command::new("gcc")
        .args([
            "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fPIC", "-c",
        ])
        .arg(&src)
        .arg("-o")
        .arg(&obj)
        .status()
        .expect("run gcc");
    assert!(ok.success(), "gcc failed for {}", src.display());
    let ok = Command::new("ar")
        .arg("rcs")
        .arg(out.join("librvl.a"))
        .arg(&obj)
        .status()
        .expect("run ar");
    assert!(ok.success(), "ar failed");
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=rvl");
    println!("cargo:rerun-if-changed={}", src.display());
}
