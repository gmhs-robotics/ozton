use std::{
    fs,
    io::{self, Write},
    path::Path,
};

const MANIFEST: &str = include_str!("starter/Cargo.toml.in");
const IGNORE: &str = include_str!("starter/gitignore");

pub(super) fn create(root: &Path, name: &str) -> Result<(), crate::AnalysisError> {
    let sdk = super::sdk::installed_sdk().unwrap_or_else(super::sdk::checkout);
    let example = sdk.join("examples/drivetrain-28002a");
    let manifest = MANIFEST.replace("__PACKAGE__", &package_name(name));
    fs::create_dir_all(root)?;
    if fs::read_dir(root)?.next().transpose()?.is_some() {
        return Err("Choose an empty project directory".into());
    }
    let staged = tempfile::tempdir_in(root)?;
    for file in ["robot.ozton", "src/main.rs", "tests/simulation/setup.json"] {
        let output = staged.path().join(file);
        if let Some(parent) = output.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::copy(example.join(file), output)?;
    }
    write_new(&staged.path().join("Cargo.toml"), manifest.as_bytes())?;
    write_new(&staged.path().join(".gitignore"), IGNORE.as_bytes())?;
    write_new(
        &staged.path().join(".gitattributes"),
        b"*.ozton -text diff=ozton\n",
    )?;
    super::load(staged.path())?;
    for entry in fs::read_dir(staged.path())? {
        let entry = entry?;
        fs::rename(entry.path(), root.join(entry.file_name()))?;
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
