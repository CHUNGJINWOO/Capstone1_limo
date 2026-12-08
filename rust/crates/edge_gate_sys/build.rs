//! 빌드 스크립트: LIMO Edge Command Gate의 **원본 C++ 코어**(`limo_dist_edge/src/edge_gate_core.cpp`)와 얇은 C 래퍼를
//! g++로 컴파일해 정적 라이브러리로 링크한다. 코어를 복사하지 않으므로 규칙 수정은 C++ 한 곳에서만 일어난다
//! (Rust 쪽 중복 구현으로 두 판이 어긋나는 문제를 피한다 — 차등 시험으로 확인된 문제였다).
//! rvl_sys와 같은 방식(외부 `cc` crate 없이 시스템 컴파일러 직접 호출 → 새 crates.io 의존성 없음).
use std::{env, path::PathBuf, process::Command};

fn run(cmd: &mut Command, what: &str) {
    let ok = cmd
        .status()
        .unwrap_or_else(|e| panic!("{what}: {e}"))
        .success();
    assert!(ok, "{what} 실패");
}

fn main() {
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("manifest dir"));
    let pkg = manifest.join("../../../capstone_ws/src/limo_dist_edge");
    let core = pkg.join("src/edge_gate_core.cpp");
    let shim = manifest.join("shim/edge_gate_shim.cpp");
    let out = PathBuf::from(env::var("OUT_DIR").expect("out dir"));
    let mut objs = Vec::new();
    for (src, name) in [(&core, "core.o"), (&shim, "shim.o")] {
        let obj = out.join(name);
        run(
            Command::new("g++")
                .args([
                    "-O2",
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-fPIC",
                    "-c",
                ])
                .arg("-I")
                .arg(pkg.join("include"))
                .arg(src)
                .arg("-o")
                .arg(&obj),
            "g++",
        );
        objs.push(obj);
        println!("cargo:rerun-if-changed={}", src.display());
    }
    println!(
        "cargo:rerun-if-changed={}",
        pkg.join("include/limo_dist_edge/edge_gate_core.hpp")
            .display()
    );
    let lib = out.join("libedgegate.a");
    run(Command::new("ar").arg("rcs").arg(&lib).args(&objs), "ar");
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=edgegate");
    println!("cargo:rustc-link-lib=dylib=stdc++"); // C++ 표준 라이브러리(std::string, deque 등)
}
