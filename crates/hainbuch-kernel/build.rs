use std::env;
use std::path::{Path, PathBuf};

fn find_occt() -> (PathBuf, PathBuf) {
    // 1. Explicit environment override (works on all platforms including Windows vcpkg/conda)
    if let Ok(root) = env::var("OCCT_ROOT").or_else(|_| env::var("CASROOT")) {
        let root_path = PathBuf::from(root);
        let inc = [
            root_path.join("include/opencascade"),
            root_path.join("Library/include/opencascade"),
            root_path.join("inc"),
            root_path.join("include"),
        ]
        .into_iter()
        .find(|p| p.join("TopoDS_Shape.hxx").exists());
        let lib = [
            root_path.join("lib"),
            root_path.join("Library/lib"),
            root_path.join("win64/vc14/lib"),
            root_path.join("lib64"),
        ]
        .into_iter()
        .find(|p| p.exists());
        if let (Some(i), Some(l)) = (inc, lib) {
            return (i, l);
        }
    }

    // 2. macOS Homebrew (Apple Silicon & Intel)
    for prefix in [
        "/opt/homebrew/opt/opencascade",
        "/usr/local/opt/opencascade",
    ] {
        let p = Path::new(prefix);
        let inc = p.join("include/opencascade");
        let lib = p.join("lib");
        if inc.join("TopoDS_Shape.hxx").exists() && lib.exists() {
            return (inc, lib);
        }
    }

    // 3. Linux standard system locations (Debian/Ubuntu/Fedora/Arch)
    for (inc_s, lib_s) in [
        ("/usr/include/opencascade", "/usr/lib/x86_64-linux-gnu"),
        ("/usr/include/opencascade", "/usr/lib/aarch64-linux-gnu"),
        ("/usr/include/opencascade", "/usr/lib64"),
        ("/usr/include/opencascade", "/usr/lib"),
        ("/usr/local/include/opencascade", "/usr/local/lib"),
    ] {
        let inc = PathBuf::from(inc_s);
        let lib = PathBuf::from(lib_s);
        if inc.join("TopoDS_Shape.hxx").exists() && lib.exists() {
            return (inc, lib);
        }
    }

    // 4. Windows vcpkg default location
    if let Ok(vcpkg) = env::var("VCPKG_ROOT") {
        for triplet in ["x64-windows", "arm64-windows"] {
            let base = PathBuf::from(&vcpkg).join("installed").join(triplet);
            let inc = base.join("include/opencascade");
            let lib = base.join("lib");
            if inc.join("TopoDS_Shape.hxx").exists() && lib.exists() {
                return (inc, lib);
            }
        }
    }

    panic!(
        "Could not locate OpenCASCADE (OCCT) headers/libraries.\n\
         Install OpenCASCADE:\n\
         - macOS:   brew install opencascade\n\
         - Ubuntu:  sudo apt install libocct-data-exchange-dev libocct-modeling-algorithms-dev libocct-modeling-data-dev\n\
         - Windows: vcpkg install opencascade:x64-windows (and set OCCT_ROOT)\n\
         Or set OCCT_ROOT to your OpenCASCADE installation directory."
    );
}

fn lib_exists(lib_dir: &Path, name: &str) -> bool {
    // Only probe dynamic libraries / DLL import libs (never `.a` static archives)
    // to preserve pure dynamic linking compliance with OCCT's LGPL-2.1 license.
    let candidates = [
        format!("lib{name}.dylib"),
        format!("lib{name}.so"),
        format!("lib{name}.dll.a"),
        format!("{name}.lib"),
    ];
    candidates.iter().any(|c| lib_dir.join(c).exists())
}

fn main() {
    println!("cargo:rerun-if-env-changed=OCCT_ROOT");
    println!("cargo:rerun-if-env-changed=CASROOT");
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-changed=cpp/occt_bridge.h");
    println!("cargo:rerun-if-changed=cpp/occt_bridge.cpp");

    let (inc_dir, lib_dir) = find_occt();

    let mut build = cxx_build::bridge("src/lib.rs");
    build
        .file("cpp/occt_bridge.cpp")
        .include("cpp")
        .include(&inc_dir)
        .define("_USE_MATH_DEFINES", None)
        .define("NOMINMAX", None)
        .flag_if_supported("-std=c++17")
        .flag_if_supported("/std:c++17")
        .flag_if_supported("/EHsc")
        .flag_if_supported("-Wno-unused-parameter")
        .flag_if_supported("-Wno-deprecated-declarations");
    build.compile("hainbuch-occt-bridge");

    println!("cargo:rustc-link-search=native={}", lib_dir.display());
    if cfg!(target_os = "macos") || cfg!(target_os = "linux") {
        println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib_dir.display());
    }

    let core_libs = [
        "TKernel",
        "TKMath",
        "TKG2d",
        "TKG3d",
        "TKGeomBase",
        "TKBRep",
        "TKGeomAlgo",
        "TKTopAlgo",
        "TKPrim",
        "TKBO",
        "TKBool",
        "TKFillet",
        "TKMesh",
        "TKShHealing",
        "TKXSBase",
        "TKOffset",
        "TKHLR",
    ];
    // Link OCCT strictly dynamically (`dylib`) for LGPL-2.1 compliance.
    for lib in core_libs {
        println!("cargo:rustc-link-lib=dylib={lib}");
    }

    // OCCT 7.8+ renamed TKSTEP/TKSTL/TKIGES to TKDESTEP/TKDESTL/TKDEIGES (plus TKDE).
    if lib_exists(&lib_dir, "TKDESTEP") {
        if lib_exists(&lib_dir, "TKDE") {
            println!("cargo:rustc-link-lib=dylib=TKDE");
        }
        println!("cargo:rustc-link-lib=dylib=TKDESTEP");
        println!("cargo:rustc-link-lib=dylib=TKDESTL");
        if lib_exists(&lib_dir, "TKDEIGES") {
            println!("cargo:rustc-link-lib=dylib=TKDEIGES");
        }
    } else {
        println!("cargo:rustc-link-lib=dylib=TKSTEP");
        println!("cargo:rustc-link-lib=dylib=TKSTEPBase");
        println!("cargo:rustc-link-lib=dylib=TKSTEPAttr");
        println!("cargo:rustc-link-lib=dylib=TKSTEP209");
        println!("cargo:rustc-link-lib=dylib=TKSTL");
        if lib_exists(&lib_dir, "TKIGES") {
            println!("cargo:rustc-link-lib=dylib=TKIGES");
        }
        if lib_exists(&lib_dir, "TKXDESTEP") {
            println!("cargo:rustc-link-lib=dylib=TKXDESTEP");
        }
    }

    // OCCT XDE / OCAF libraries for flat named + colored AP214 assembly STEP export (STEPCAFControl_Writer).
    for xde_lib in ["TKXCAF", "TKCAF", "TKLCAF", "TKCDF", "TKVCAF", "TKService"] {
        if lib_exists(&lib_dir, xde_lib) {
            println!("cargo:rustc-link-lib=dylib={xde_lib}");
        }
    }
}
