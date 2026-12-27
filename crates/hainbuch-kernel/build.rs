use std::env;
use std::path::{Path, PathBuf};

fn has_occt_headers(inc_dir: &Path) -> bool {
    inc_dir.join("TopoDS_Shape.hxx").exists()
}

fn has_occt_libs(lib_dir: &Path) -> bool {
    lib_dir.exists() && lib_exists(lib_dir, "TKernel")
}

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
        .find(|p| has_occt_headers(p));
        let lib = [
            root_path.join("lib"),
            root_path.join("Library/lib"),
            root_path.join("win64/vc14/lib"),
            root_path.join("lib64"),
        ]
        .into_iter()
        .find(|p| has_occt_libs(p));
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
        if has_occt_headers(&inc) && has_occt_libs(&lib) {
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
        if has_occt_headers(&inc) && has_occt_libs(&lib) {
            return (inc, lib);
        }
    }

    // 4. vcpkg installed triplets (Windows, Linux, macOS)
    if let Ok(vcpkg) = env::var("VCPKG_ROOT") {
        let mut triplets: Vec<String> = Vec::new();
        if let Ok(default_triplet) = env::var("VCPKG_DEFAULT_TRIPLET") {
            if !default_triplet.trim().is_empty() {
                triplets.push(default_triplet);
            }
        }
        for t in [
            "x64-windows",
            "arm64-windows",
            "x64-windows-release",
            "x64-linux",
            "arm64-linux",
            "arm64-osx",
            "x64-osx",
        ] {
            if !triplets.iter().any(|existing| existing == t) {
                triplets.push(t.to_string());
            }
        }
        for triplet in triplets {
            let base = PathBuf::from(&vcpkg).join("installed").join(&triplet);
            let inc = [base.join("include/opencascade"), base.join("include")]
                .into_iter()
                .find(|p| has_occt_headers(p));
            let lib = base.join("lib");
            if let Some(i) = inc {
                if has_occt_libs(&lib) {
                    return (i, lib);
                }
            }
        }
    }

    panic!(
        "Could not locate OpenCASCADE (OCCT) headers/libraries.\n\
         Install OpenCASCADE:\n\
         - macOS:   brew install opencascade\n\
         - Ubuntu:  sudo apt install libocct-data-exchange-dev libocct-modeling-algorithms-dev libocct-modeling-data-dev libocct-ocaf-dev\n\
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
    println!("cargo:rerun-if-env-changed=VCPKG_ROOT");
    println!("cargo:rerun-if-env-changed=VCPKG_DEFAULT_TRIPLET");
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-changed=cpp/occt_bridge.h");
    println!("cargo:rerun-if-changed=cpp/occt_bridge.cpp");

    let (inc_dir, lib_dir) = find_occt();

    for required_hdr in ["IGESControl_Reader.hxx", "STEPCAFControl_Writer.hxx"] {
        if !inc_dir.join(required_hdr).exists() {
            panic!(
                "Missing required OpenCASCADE header `{required_hdr}` in `{}`.\n\
                 Ensure both Data Exchange and OCAF/XDE development packages are installed \
                 (e.g. `sudo apt install libocct-data-exchange-dev libocct-ocaf-dev` on Ubuntu/Debian).",
                inc_dir.display()
            );
        }
    }
    let uses_occt_78_de = lib_exists(&lib_dir, "TKDESTEP");
    let iges_lib = if uses_occt_78_de {
        "TKDEIGES"
    } else {
        "TKIGES"
    };
    if !lib_exists(&lib_dir, iges_lib) {
        panic!(
            "Missing required OpenCASCADE IGES library `{iges_lib}` in `{}` \
             (install `libocct-data-exchange-dev`).",
            lib_dir.display()
        );
    }
    for required_xde in ["TKXCAF", "TKCAF", "TKLCAF", "TKCDF"] {
        if !lib_exists(&lib_dir, required_xde) {
            panic!(
                "Missing required OpenCASCADE OCAF/XDE library `{required_xde}` in `{}` \
                 (install `libocct-ocaf-dev`).",
                lib_dir.display()
            );
        }
    }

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
    // Prevent fatal MSVC COFF section limit (C1128) on the ~15k-line occt_bridge.cpp TU,
    // especially during unoptimized Windows debug/test builds.
    if build.get_compiler().is_like_msvc() {
        build.flag("/bigobj");
    }
    build.compile("hainbuch-occt-bridge");

    println!("cargo:rustc-link-search=native={}", lib_dir.display());
    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os == "macos" || target_os == "linux" {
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
    if uses_occt_78_de {
        if lib_exists(&lib_dir, "TKDE") {
            println!("cargo:rustc-link-lib=dylib=TKDE");
        }
        println!("cargo:rustc-link-lib=dylib=TKDESTEP");
        println!("cargo:rustc-link-lib=dylib=TKDESTL");
        println!("cargo:rustc-link-lib=dylib=TKDEIGES");
    } else {
        println!("cargo:rustc-link-lib=dylib=TKSTEP");
        println!("cargo:rustc-link-lib=dylib=TKSTEPBase");
        println!("cargo:rustc-link-lib=dylib=TKSTEPAttr");
        println!("cargo:rustc-link-lib=dylib=TKSTEP209");
        println!("cargo:rustc-link-lib=dylib=TKSTL");
        println!("cargo:rustc-link-lib=dylib=TKIGES");
        if lib_exists(&lib_dir, "TKXDESTEP") {
            println!("cargo:rustc-link-lib=dylib=TKXDESTEP");
        }
    }

    // OCCT XDE / OCAF libraries for STEP AP214/AP242 XCAF & semantic PMI export (STEPCAFControl_Writer).
    for xde_lib in ["TKXCAF", "TKCAF", "TKLCAF", "TKCDF"] {
        println!("cargo:rustc-link-lib=dylib={xde_lib}");
    }
    for opt_xde_lib in ["TKVCAF", "TKService"] {
        if lib_exists(&lib_dir, opt_xde_lib) {
            println!("cargo:rustc-link-lib=dylib={opt_xde_lib}");
        }
    }
}
