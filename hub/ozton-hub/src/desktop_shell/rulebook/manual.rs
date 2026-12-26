//! Read the edition used by the referee. Only an exact, verified PDF is parsed.
use std::{collections::BTreeMap, fs, io::Write, time::Duration};

use sha2::{Digest, Sha256};

pub(super) const EDITION: &str = "V5RC Override v2.2";
pub(super) const URL: &str =
    "https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.2.pdf?v=860f770d";
const HASH: &str = "860f770d59eafd0be25b12c7a1c54cf2837a9ea7e94aaa17a7c372f76cab95a0";
const BYTES: u64 = 22_306_323;

pub(super) struct Rule {
    pub page: usize,
    pub paragraphs: Vec<String>,
}

pub(super) type Book = BTreeMap<&'static str, Rule>;

// Physical PDF pages, including the page containing the next heading.
const SECTIONS: &[(&str, usize, usize, &str)] = &[
    ("SC1", 28, 28, "<SC2>"),
    ("SC4", 30, 31, "<SC5>"),
    ("SG1", 34, 35, "<SG2>"),
    ("SG2", 35, 36, "<SG3>"),
    ("SG3", 36, 36, "<SG4>"),
    ("SG4", 36, 37, "<SG5>"),
    ("SG5", 37, 37, "<SG6>"),
    ("SG6", 37, 37, "<SG7>"),
    ("SG7", 37, 39, "<SG8>"),
    ("SG8", 39, 40, "<SG9>"),
    ("SG9", 40, 41, "<SG10>"),
    ("SG10", 41, 42, "<SG11>"),
    ("SG11", 42, 44, "<SG12>"),
    ("SG12", 44, 45, "<SG13>"),
    ("SG13", 45, 45, "Safety Rules"),
    ("RSC2", 59, 60, "<RSC3>"),
    ("R2", 65, 66, "<R3>"),
    ("R3", 66, 67, "<R4>"),
    ("R10", 71, 71, "<R11>"),
    ("R11", 71, 71, "<R12>"),
];

pub(super) fn parent(code: &str) -> &str {
    code.trim_end_matches(|c: char| c.is_ascii_lowercase())
}

fn verified(bytes: &[u8]) -> bool {
    bytes.len() as u64 == BYTES && format!("{:x}", Sha256::digest(bytes)) == HASH
}

fn download() -> Result<Vec<u8>, String> {
    let bytes = ureq::get(URL)
        .config()
        .timeout_global(Some(Duration::from_secs(45)))
        .build()
        .call()
        .and_then(|mut response| {
            response
                .body_mut()
                .with_config()
                .limit(BYTES + 1)
                .read_to_vec()
        })
        .map_err(|e| format!("Could not load the manual. {e}"))?;
    if !verified(&bytes) {
        return Err("The downloaded PDF does not match the referee edition.".into());
    }
    Ok(bytes)
}

pub(super) fn load() -> Result<Book, String> {
    let dir = ozton_analysis::journal::settings_dir().join("manuals");
    let path = dir.join("vex-v5-override-game-manual-v2.2.pdf");
    if let Ok(file) = fs::File::open(&path) {
        use std::io::Read;
        let mut bytes = Vec::new();
        if file.take(BYTES + 1).read_to_end(&mut bytes).is_ok() && verified(&bytes) {
            return extract(bytes);
        }
    }
    let bytes = download()?;
    let save = || -> std::io::Result<()> {
        fs::create_dir_all(&dir)?;
        let mut tmp = tempfile::NamedTempFile::new_in(&dir)?;
        tmp.write_all(&bytes)?;
        tmp.persist(&path)?;
        Ok(())
    };
    if let Err(error) = save() {
        crate::desktop_journal::event("WARN", "manual", format!("Cannot cache PDF: {error}"));
    }
    extract(bytes)
}

fn extract(bytes: Vec<u8>) -> Result<Book, String> {
    let pdf = pdf_oxide::PdfDocument::from_bytes(bytes).map_err(|e| e.to_string())?;
    let mut pages = BTreeMap::new();
    let mut book = Book::new();
    for &(code, first, last, end) in SECTIONS {
        let mut text = String::new();
        for page in first..=last {
            if let std::collections::btree_map::Entry::Vacant(slot) = pages.entry(page) {
                let content = pdf.extract_text(page - 1).map_err(|e| e.to_string())?;
                let mut body = String::new();
                // Chromium paints the callout title last. On these continuation
                // pages it precedes the first paragraph in reading order.
                if matches!(page, 36 | 40 | 67) && content.lines().any(|l| l == "Caution") {
                    body.push_str("Caution\n");
                }
                for line in content.lines().skip(1).map(str::trim) {
                    if line == "Caution" || line.starts_with("Version 2.2 - Copyright") {
                        continue;
                    }
                    body.push_str(line);
                    body.push('\n');
                }
                slot.insert(body);
            }
            text.push_str(&pages[&page]);
        }
        let start = format!("<{code}>");
        let content = text
            .split_once(&start)
            .and_then(|(_, s)| s.split_once(&format!("\n{end}")))
            .ok_or_else(|| format!("Could not locate the full text of {code}."))?
            .0;
        book.insert(
            code,
            Rule {
                page: first,
                paragraphs: paragraphs(content),
            },
        );
    }
    Ok(book)
}

fn paragraphs(text: &str) -> Vec<String> {
    let mut result: Vec<String> = Vec::new();
    for line in text.lines().map(str::trim).filter(|s| !s.is_empty()) {
        let item = line
            .split_once(". ")
            .is_some_and(|(n, _)| n.len() <= 3 && n.bytes().all(|c| c.is_ascii_alphanumeric()));
        let heading =
            line.starts_with("Figure ") || line == "Violation Notes:" || line == "Caution";
        if !item && !heading {
            if let Some(prev) = result
                .last_mut()
                .filter(|p| !p.ends_with(['.', ':', '!', '?']) && *p != "Caution")
            {
                prev.push(' ');
                prev.push_str(line);
                continue;
            }
        }
        result.push(line.to_owned());
    }
    result
}

#[cfg(test)]
mod tests;
