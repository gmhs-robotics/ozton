use super::*;

#[test]
fn create_move_and_reopen_a_robot_without_overwriting_student_code() {
    let home = tempfile::tempdir().unwrap();
    let project = home.path().join("My Robot");
    let initialize = |dir: &Path| {
        dispatch(&[
            "init".into(),
            dir.to_str().unwrap().into(),
            "Robot".into(),
            "drivetrain".into(),
        ])
    };
    let created = initialize(&project).unwrap();
    let new_home = home.path().join("Moved Robot");
    std::fs::rename(project, &new_home).unwrap();
    let source = new_home.join("src/main.rs");
    let mut program = std::fs::read_to_string(&source).unwrap();
    assert!(program.contains("Drivetrain Test"));
    program.push_str("\n// my changes\n");
    std::fs::write(&source, &program).unwrap();
    assert!(initialize(&new_home).is_err());
    assert_eq!(std::fs::read_to_string(&source).unwrap(), program);
    let path = new_home.join("ozton.json");
    let check = dispatch(&["validate".into(), path.to_str().unwrap().into()]).unwrap();
    assert_eq!(check["result"]["project"]["name"], "Robot");
    assert_eq!(check["result"]["valid"], true);
    assert_eq!(created["result"]["warnings"], check["result"]["warnings"]);
    assert_eq!(check["result"]["project"]["geometry_measured"], true);
    let metadata: Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    assert!(metadata.get("drive").is_none());
}
