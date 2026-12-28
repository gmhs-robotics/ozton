use super::{list, Purpose};

#[test]
fn chooser_keeps_folders_and_filters_non_recordings() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    std::fs::create_dir(dir.join("Projects")).unwrap();
    for file in ["Cargo.toml", "test.LOG", "test.log.bak"] {
        std::fs::write(dir.join(file), "").unwrap();
    }
    let projects = list(dir, &Purpose::Project).unwrap();
    assert_eq!(projects.len(), 2);
    assert_eq!(projects[0].path, dir);
    assert!(!projects[0].folder);
    let recordings = list(dir, &Purpose::Recording).unwrap();
    assert_eq!(recordings.len(), 2);
    assert!(recordings[0].folder);
    assert_eq!(recordings[1].name, "test.LOG");
    let compare = Purpose::Compare(Some(dir.join("test.LOG")));
    assert_eq!(list(dir, &compare).unwrap().len(), 1);
    let sd = list(dir, &Purpose::MountSd(1)).unwrap();
    assert_eq!(sd[0].name, "Use this folder");
    assert!(list(&dir.join("missing"), &Purpose::Create).is_err());
}
