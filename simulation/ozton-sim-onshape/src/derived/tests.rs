use super::*;

#[test]
fn remap_only_unique_mirrored_hinge_and_preserve_pose() {
    let mut doc: OnshapeAssembly = serde_json::from_str(
        r#"{
      "rootAssembly":{"instances":[{"id":"a","elementId":"s"},{"id":"b","elementId":"t"}]},
      "subAssemblies":[
        {"elementId":"s","instances":[{"id":"p","name":"pilot"},{"id":"q","name":"lever"}],
         "features":[{"id":"h","featureType":"mate","featureData":{
             "mateType":"REVOLUTE","matedEntities":[
                {"matedOccurrence":["p"],"matedCS":{"origin":[0,0,0.1],"zAxis":[0,0,1]}},
                {"matedOccurrence":["q"],"matedCS":{"zAxis":[0,0,1]}}
             ]}}]},
        {"elementId":"t","instances":[{"id":"r","name":"lever"},{"id":"v","name":"pilot"}],
         "parametricInstances":[{"type":"Derived Assembly Mirror"}]}
      ]}"#,
    )
    .unwrap();
    for (parent, id, z) in [
        ("a", "p", 1.),
        ("a", "q", 1.1),
        ("b", "v", -1.),
        ("b", "r", -1.1),
    ] {
        doc.root_assembly.occurrences.push(Occurrence {
            path: vec![parent.into(), id.into()],
            transform: translate([0., 0., z]),
            ..Default::default()
        });
    }
    let (resolved, _) = resolve(&doc);
    let entities = &resolved.sub_assemblies[1].features[0]
        .feature_data
        .mated_entities;
    assert_eq!(entities[0].mated_occurrence, ["v"]);
    assert_eq!(entities[1].mated_occurrence, ["r"]);
    assert!(norm(entities[1].mated_cs.as_ref().unwrap().origin) < 1e-10);
    assert_eq!(
        resolved.root_assembly.occurrences[3].transform,
        translate([0., 0., -1.1])
    );
    assert!(doc.sub_assemblies[1].features.is_empty());
    doc.root_assembly.occurrences[2].transform = translate([1., 0., -1.]);
    assert!(resolve(&doc).0.sub_assemblies[1].features.is_empty());
}
