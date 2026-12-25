use std::{
    fs,
    io::{self, Write},
    path::Path,
};

const MANIFEST: &str = include_str!("starter/Cargo.toml.in");
const CONFIG: &str = include_str!("../../../../robot/.cargo/config.toml");
const TOOLCHAIN: &str = include_str!("../../../../rust-toolchain.toml");
const MAIN: &str = include_str!("starter/main.rs");
const IGNORE: &str = include_str!("starter/gitignore");

pub(super) fn create(root: &Path, name: &str, metadata: &[u8]) -> Result<(), String> {
    let manifest = MANIFEST
        .replace("__PACKAGE__", &package_name(name))
        .replace("__DEPENDENCY__", &dependency()?);
    fs::create_dir_all(root).map_err(|e| format!("Cannot create {}: {e}", root.display()))?;
    if fs::read_dir(root)
        .map_err(|e| e.to_string())?
        .next()
        .transpose()
        .map_err(|e| e.to_string())?
        .is_some()
    {
        return Err("Choose an empty directory or an existing Rust robot project".into());
    }

    let mut files = Vec::new();
    let mut dirs = Vec::new();
    let result: io::Result<()> = (|| {
        for name in [".cargo", "src", "cad", "runs"] {
            let dir = root.join(name);
            fs::create_dir(&dir)?;
            dirs.push(dir);
        }
        for (name, content) in [
            (".cargo/config.toml", CONFIG.as_bytes()),
            ("src/main.rs", MAIN.as_bytes()),
            ("rust-toolchain.toml", TOOLCHAIN.as_bytes()),
            (".gitignore", IGNORE.as_bytes()),
            ("Cargo.toml", manifest.as_bytes()),
            ("ozton.json", metadata),
        ] {
            let file = root.join(name);
            write_new(&file, content)?;
            files.push(file);
        }
        Ok(())
    })();
    if let Err(error) = result {
        for file in files.into_iter().rev() {
            let _ = fs::remove_file(file);
        }
        for dir in dirs.into_iter().rev() {
            let _ = fs::remove_dir(dir);
        }
        return Err(format!("Cannot initialize {}: {error}", root.display()));
    }
    Ok(())
}

pub(super) fn write_new(path: &Path, content: &[u8]) -> io::Result<()> {
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut file = tempfile::NamedTempFile::new_in(parent)?;
    file.write_all(content)?;
    file.persist_noclobber(path).map_err(|err| err.error)?;
    Ok(())
}

fn package_name(name: &str) -> String {
    let slug = name
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|word| !word.is_empty())
        .collect::<Vec<_>>()
        .join("-")
        .to_ascii_lowercase();
    if slug.is_empty() {
        "ozton-robot".into()
    } else {
        format!("ozton-{slug}")
    }
}

fn dependency() -> Result<String, String> {
    let local = std::env::var_os("OZTON_FIRMWARE_PATH").map(std::path::PathBuf::from);
    if let Some(local) = local {
        let path = std::path::absolute(&local).map_err(|e| e.to_string())?;
        if !path.join("Cargo.toml").is_file() {
            return Err("OZTON_FIRMWARE_PATH must point to the robot/ozton package".into());
        }
        let path = path
            .to_str()
            .ok_or("OZTON_FIRMWARE_PATH must be valid UTF-8")?;
        return Ok(format!("{{ path = {} }}", toml::Value::String(path.into())));
    }
    Ok(format!(
        "{{ git = \"https://github.com/gmhs-robotics/ozton\", tag = \"v{}\" }}",
        env!("CARGO_PKG_VERSION")
    ))
}
