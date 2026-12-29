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
pub const EMPTY_CAD_PATH: &str = "cad/empty.gltf";
const EMPTY_CAD: &[u8] = include_bytes!("starter/empty.gltf");

pub(super) fn create(
    root: &Path,
    mut project: super::Project,
    drivetrain: bool,
) -> Result<Vec<String>, crate::AnalysisError> {
    let (dependency, bundle) = super::sdk::firmware()?;
    let example = super::sdk::installed_sdk()
        .unwrap_or_else(super::sdk::checkout)
        .join("examples/drivetrain-28002a");
    let main = if drivetrain {
        fs::read(example.join("src/main.rs"))
            .map_err(|e| format!("Cannot open the drivetrain example: {e}"))?
    } else {
        MAIN.as_bytes().to_vec()
    };
    let manifest = MANIFEST
        .replace("__PACKAGE__", &package_name(&project.name))
        .replace("__DEPENDENCY__", &dependency);
    fs::create_dir_all(root).map_err(|e| format!("Cannot create {}: {e}", root.display()))?;
    if fs::read_dir(root)?.next().transpose()?.is_some() {
        return Err("Choose an empty directory or an existing Rust robot project".into());
    }

    let mut files = Vec::new();
    let mut dirs = Vec::new();
    let result: io::Result<Vec<String>> = (|| {
        for name in [".cargo", "src", "cad", "runs"] {
            let dir = root.join(name);
            fs::create_dir(&dir)?;
            dirs.push(dir);
        }
        if let Some(source) = bundle {
            let vendor = root.join("vendor");
            fs::create_dir(&vendor)?;
            dirs.push(vendor.clone());
            super::sdk::copy_bundle(
                &source,
                &vendor.join(format!("ozton-{}", super::sdk::VERSION)),
            )?;
        }
        if drivetrain {
            use ozton_robot_model::{RobotCadBundle, BUNDLE_DIR};
            super::sdk::copy_bundle(&example.join(BUNDLE_DIR), &root.join(BUNDLE_DIR))?;
            // Once attached, the physical description owns the robot's name.
            let mut bundle = RobotCadBundle::load_from_project(root).map_err(io::Error::other)?;
            bundle.manifest.name.clone_from(&project.name);
            super::apply_description(&mut project, &bundle.description())
                .map_err(io::Error::other)?;
            bundle.save().map_err(io::Error::other)?;
        } else {
            write_new(&root.join(EMPTY_CAD_PATH), EMPTY_CAD)?;
        }
        for (name, content) in [
            (".cargo/config.toml", CONFIG.as_bytes()),
            ("src/main.rs", main.as_slice()),
            ("rust-toolchain.toml", TOOLCHAIN.as_bytes()),
            (".gitignore", IGNORE.as_bytes()),
            ("Cargo.toml", manifest.as_bytes()),
        ] {
            let file = root.join(name);
            write_new(&file, content)?;
            files.push(file);
        }
        super::storage::write_metadata(root, &project)
    })();
    Ok(result.map_err(|error| {
        for file in files.into_iter().rev() {
            let _ = fs::remove_file(file);
        }
        for dir in dirs.into_iter().rev() {
            let _ = fs::remove_dir_all(dir);
        }
        format!("Cannot initialize {}: {error}", root.display())
    })?)
}

pub(super) fn add_empty_cad_if_missing(root: &Path) -> io::Result<()> {
    match root.join(ozton_robot_model::BUNDLE_DIR).symlink_metadata() {
        Ok(_) => return Ok(()),
        Err(error) if error.kind() == io::ErrorKind::NotFound => {}
        Err(error) => return Err(error),
    }
    match write_new(&root.join(EMPTY_CAD_PATH), EMPTY_CAD) {
        Err(error) if error.kind() == io::ErrorKind::AlreadyExists => Ok(()),
        result => result,
    }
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
