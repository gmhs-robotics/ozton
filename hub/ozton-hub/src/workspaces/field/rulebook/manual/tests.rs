use super::*;

#[test]
fn clause_links_resolve_to_the_entire_parent_rule() {
    for code in ["SG1a", "SG1f", "SG7e", "RSC2", "R10", "SC4"] {
        assert!(SECTIONS.iter().any(|(rule, ..)| *rule == parent(code)));
    }
    assert_eq!(parent("SG1e"), "SG1");
    assert!(!verified(b"unexpected response"));
}

#[test]
fn line_wraps_keep_clause_labels_and_punctuation() {
    assert_eq!(
        paragraphs("Test rule.\na. First\npart.\nb. Second part."),
        ["Test rule.", "a. First part.", "b. Second part."]
    );
}

/// Generated independently from the printed section boundaries with Poppler
/// pdftotext -layout, removing page furniture, headings and whitespace only.
#[test]
#[ignore = "requires the official Override v2.2 PDF in OZTON_OVERRIDE_MANUAL"]
fn official_rule_text_matches_the_printed_edition() {
    let path = std::env::var_os("OZTON_OVERRIDE_MANUAL").expect("set OZTON_OVERRIDE_MANUAL");
    let bytes = fs::read(path).unwrap();
    assert!(verified(&bytes));
    let book = extract(bytes).unwrap();
    let mut hash = Sha256::new();
    for &(code, ..) in SECTIONS {
        let compact = book[code]
            .paragraphs
            .concat()
            .split_whitespace()
            .collect::<String>();
        assert!(!compact.is_empty(), "{code}");
        eprintln!("{code} {} characters", compact.chars().count());
        hash.update(compact);
    }
    assert_eq!(
        format!("{:x}", hash.finalize()),
        "84e0a496a538fdb3888b523ea411421eb46a926e1b2948d3ac715680a0af8141"
    );
}
