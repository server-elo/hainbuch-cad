fn main() {
    println!("cargo:rerun-if-env-changed=CARGO_PKG_VERSION");
    println!("cargo:rerun-if-changed=../../assets/HainbuchCAD.ico");
    #[cfg(windows)]
    {
        let pkg_ver = env!("CARGO_PKG_VERSION");
        let win_ver = format!("{pkg_ver}.0");
        let mut res = winresource::WindowsResource::new();
        let ico = std::path::Path::new("../../assets/HainbuchCAD.ico");
        if ico.exists() {
            res.set_icon(ico.to_str().unwrap());
        }
        res.set("ProductName", "Hainbuch CAD");
        res.set(
            "FileDescription",
            "Hainbuch CAD - Parametric 3D Mechanical CAD",
        );
        res.set("CompanyName", "Hainbuch CAD");
        res.set("FileVersion", &win_ver);
        res.set("ProductVersion", &win_ver);
        let _ = res.compile();
    }
}
