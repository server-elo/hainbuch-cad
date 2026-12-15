fn main() {
    #[cfg(windows)]
    {
        let mut res = winresource::WindowsResource::new();
        let ico = std::path::Path::new("../../assets/HainbuchCAD.ico");
        if ico.exists() {
            res.set_icon(ico.to_str().unwrap());
        }
        res.set("ProductName", "Hainbuch CAD");
        res.set("FileDescription", "Hainbuch CAD — Parametric 3D Mechanical CAD");
        res.set("CompanyName", "Hainbuch");
        res.set("FileVersion", "1.0.0.0");
        res.set("ProductVersion", "1.0.0.0");
        let _ = res.compile();
    }
}
