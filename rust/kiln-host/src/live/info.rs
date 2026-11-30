//! util.py's system and software information (get_cpu_info,
//! get_device_info, get_linux_version, get_version_from_file,
//! dump_mcu_build) and klippy.py main()'s "versions" text.
//!
//! The version comes from klippy's `.version` file (get_git_version's
//! fallback): the printer's klippy is not a git checkout, so the git path
//! is not ported (Branch, Remote, Tracked URL stay "?").

use kiln_serial::log;

/// util._try_read_file(filename, maxsize)
fn try_read_file(filename: &str, maxsize: usize) -> Option<String> {
    use std::io::Read;
    let mut f = match std::fs::File::open(filename) {
        Ok(f) => f,
        Err(e) => {
            log::debug(&format!("Exception on read {filename}: {}", kiln_serial::sys::py_oserror(&e, filename)));
            return None;
        }
    };
    let mut buf = Vec::new();
    let _ = (&mut f).take(maxsize as u64).read_to_end(&mut buf);
    Some(String::from_utf8_lossy(&buf).into_owned())
}

/// util.get_cpu_info()
pub fn get_cpu_info() -> String {
    let Some(data) = try_read_file("/proc/cpuinfo", 1024 * 1024) else { return "?".into() };
    let mut core_count = 0;
    let mut model_name = None;
    for l in data.split('\n') {
        let Some((k, v)) = l.split_once(':') else { continue };
        let (k, v) = (kiln_py::strip(k), kiln_py::strip(v));
        if k == "processor" {
            core_count += 1;
        }
        // dict(lines): the last one wins
        if k == "model name" {
            model_name = Some(v.to_string());
        }
    }
    format!("{} core {}", core_count, model_name.as_deref().unwrap_or("?"))
}

/// util.get_device_info()
pub fn get_device_info() -> String {
    let data = try_read_file("/proc/device-tree/model", 32 * 1024)
        .or_else(|| try_read_file("/sys/class/dmi/id/product_name", 32 * 1024));
    match data {
        None => "?".into(),
        Some(d) => kiln_py::strip(d.trim_end_matches([' ', '\0'])).to_string(),
    }
}

/// util.get_linux_version()
pub fn get_linux_version() -> String {
    match try_read_file("/proc/version", 32 * 1024) {
        None => "?".into(),
        Some(d) => kiln_py::strip(&d).to_string(),
    }
}

/// util.get_version_from_file(klippy_src)
pub fn get_version_from_file(klippy_src: &str) -> String {
    match try_read_file(&format!("{klippy_src}/.version"), 32 * 1024) {
        None => "?".into(),
        Some(d) => d.trim_end_matches(kiln_py::is_space).to_string(),
    }
}

/// Python repr of a list of str (sys.argv)
pub fn repr_list(v: &[String]) -> String {
    format!("[{}]", v.iter().map(|s| kiln_py::repr_str(s)).collect::<Vec<_>>().join(", "))
}

/// util.dump_file_stats(build_dir, filename)
fn dump_file_stats(build_dir: &str, filename: &str) {
    let fname = format!("{build_dir}/{filename}");
    match std::fs::metadata(&fname) {
        Ok(m) => {
            let mtime = m.modified().ok().and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok()).map(|d| d.as_secs() as i64).unwrap_or(0);
            log::info(&format!("Build file {}({}): {}", fname, m.len(), super::log::asctime(&super::log::localtime(mtime))));
        }
        Err(_) => log::info(&format!("No build file {fname}")),
    }
}

/// util.dump_mcu_build(): the last MCU build next to klippy (klippy/..)
pub fn dump_mcu_build(klippy_dir: &str) {
    let build_dir = format!("{klippy_dir}/..");
    dump_file_stats(&build_dir, ".config");
    if let Some(data) = try_read_file(&format!("{build_dir}/.config"), 32 * 1024) {
        log::info(&format!("========= Last MCU build config =========\n{data}======================="));
    }
    dump_file_stats(&build_dir, "out/klipper.dict");
    if let Some(data) = try_read_file(&format!("{build_dir}/out/klipper.dict"), 32 * 1024)
        && let Ok(j) = serde_json::from_str::<serde_json::Value>(&data)
    {
        let s = |k: &str| j.get(k).and_then(|v| v.as_str()).unwrap_or("").to_string();
        log::info(&format!("Last MCU build version: {}", s("version")));
        log::info(&format!("Last MCU build tools: {}", s("build_versions")));
        let parts: Vec<String> = j
            .get("config")
            .and_then(|c| c.as_object())
            .map(|o| o.iter().map(|(k, v)| format!("{k}={}", v.as_str().map(str::to_string).unwrap_or_else(|| v.to_string()))).collect())
            .unwrap_or_default();
        log::info(&format!("Last MCU build config: {}", parts.join(" ")));
    }
    dump_file_stats(&build_dir, "out/klipper.elf");
}

/// klippy.py main()'s start_args info and "versions" text
pub struct Versions {
    pub software_version: String,
    pub cpu_info: String,
    pub device: String,
    pub linux_version: String,
    pub text: String,
}

/// main(): git_info (from .version), cpu, device, linux, the versions text
pub fn versions(argv: &[String], klippy_dir: &str) -> Versions {
    let software_version = get_version_from_file(klippy_dir);
    let extra_git_desc = "\nBranch: ?\nRemote: ?\nTracked URL: ?";
    let cpu_info = get_cpu_info();
    let device = get_device_info();
    let linux_version = get_linux_version();
    let text = [
        format!("Args: {}", repr_list(argv)),
        format!("Git version: {}{}", kiln_py::repr_str(&software_version), extra_git_desc),
        format!("CPU: {cpu_info}"),
        format!("Device: {device}"),
        format!("Linux: {linux_version}"),
        // (sys.version: kiln-host runs no Python)
        format!("Python: {}", kiln_py::repr_str(&format!("kiln-host {} (Rust, no Python)", env!("CARGO_PKG_VERSION")))),
    ]
    .join("\n");
    Versions { software_version, cpu_info, device, linux_version, text }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn argv_repr() {
        assert_eq!(repr_list(&["a.py".into(), "it's".into()]), "['a.py', \"it's\"]");
    }
}
