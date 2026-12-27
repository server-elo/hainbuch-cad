fn main() {
    println!("cargo:rerun-if-env-changed=CARGO_PKG_VERSION");
    println!("cargo:rerun-if-changed=../../assets/HainbuchCAD.ico");
    #[cfg(windows)]
    {
        const ICON_PATH: &str = "../../assets/HainbuchCAD.ico";
        let pkg_ver = env!("CARGO_PKG_VERSION");
        let win_ver = format!("{pkg_ver}.0");
        let mut res = winresource::WindowsResource::new();
        if std::path::Path::new(ICON_PATH).exists() {
            res.set_icon(ICON_PATH);
        }
        res.set("ProductName", "Hainbuch CAD");
        res.set(
            "FileDescription",
            "Hainbuch CAD - Parametric 3D Mechanical CAD",
        );
        res.set("CompanyName", "Hainbuch CAD");
        res.set("FileVersion", &win_ver);
        res.set("ProductVersion", &win_ver);
        if let Err(err) = res.compile() {
            eprintln!(
                "error: failed to compile Windows executable resources for Hainbuch CAD: {err}"
            );
            std::process::exit(1);
        }
    }
}
