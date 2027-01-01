//! US list prices in cents per retail package. Sources are the product pages
//! returned by Product::store_link(). Keep unverified and legacy items unpriced.
mod packs {
    //! Homogeneous retail packages (US cents, pieces per pack).
    pub(super) fn price(sku: &str) -> Option<(u32, usize)> {
        Some(match sku {
            "276-4810" => (38499, 1),
            "276-4811" => (7699, 1),
            "276-4831" => (4879, 1),
            "276-4852" | "276-4840" => (4999, 1),
            "276-6050" => (4429, 1),
            "276-4855" => (5549, 1),
            "276-4842" => (3349, 1),
            "276-5840" | "276-5841" | "276-5842" => (1329, 1),
            "276-9044" => (2449, 4),
            "276-8106" | "276-8026" => (2449, 2),
            "276-8107" => (3089, 2),
            "276-1496" => (1225, 4),
            "276-8098" => (999, 2),
            "276-7771" => (1439, 2),
            "276-8103" => (1649, 2),
            "276-8877" | "276-8878" | "276-8879" | "276-8881" | "276-8882" => (1999, 4),
            "276-8823" => (2199, 4),
            "276-8076" | "228-6633" => (649, 10),
            "276-8077" | "228-6634" => (879, 10),
            "275-1089" => (349, 20),
            "276-3990" => (449, 10),
            "276-2251" => (2429, 12),
            "276-7572" | "276-7747" | "276-7573" | "276-7748" => (1899, 8),
            "276-7574" => (1899, 6),
            "276-7749" => (1899, 4),
            "276-3877" | "276-3880" => (1599, 4),
            "276-6103" => (999, 16),
            "276-6101" | "276-1209" => (629, 10),
            "228-3510" => (799, 30),
            "276-2016" => (999, 6),
            "276-8383" | "275-1017" | "275-1018" => (999, 10),
            "276-8235" => (1439, 20),
            "276-8034" => (1649, 20),
            "275-1024" => (629, 200),
            "275-1027" => (499, 100),
            "276-5007" => (1225, 100),
            "276-4993" | "276-4994" => (739, 100),
            "276-4995" | "276-4996" => (879, 100),
            "276-4997" | "276-4998" => (649, 50),
            "276-4999" => (739, 50),
            "276-5004" => (649, 25),
            "276-8016" => (629, 25),
            "275-1013" | "275-1014" => (379, 10),
            "275-1015" | "275-1016" => (499, 10),
            "275-1019" => (729, 4),
            "275-1020" => (879, 4),
            "275-1021" => (999, 4),
            "275-1022" => (1119, 4),
            "275-1023" => (1229, 4),
            _ => return None,
        })
    }
}
use super::Product;

pub const AS_OF: &str = "Dec 2026";

#[derive(Clone, Copy, Debug)]
pub struct Offer {
    pub sku: &'static str,
    pub cents: u32,
    pub contents: Contents,
}

#[derive(Clone, Copy, Debug)]
pub enum Contents {
    Pack(usize),
    /// Multiple variants in one kit. A separate slot for each size or insert type.
    Kit {
        slot: u8,
        per_kit: usize,
    },
    Chain {
        links: usize,
        per_pack: usize,
    },
    /// Structural stock in holes or shaft stock in thousandths of an inch.
    Stock {
        cut: u32,
        length: u32,
        per_pack: usize,
    },
}

impl Product {
    pub fn offer(&self, label: &str) -> Option<Offer> {
        use Contents::*;
        let sku = match self.key.as_str() {
            "cartridge/blue" => "276-5842",
            "cartridge/green" => "276-5841",
            "cartridge/red" => "276-5840",
            "276-2013" => standoff(label)?,
            // Use the currently listed hubbed 30A four-pack.
            "flex/flex_2_0_30a" => "276-8823",
            _ => *self.skus.iter().find(|s| !s.starts_with("217-"))?,
        };
        if let Some((cents, qty)) = packs::price(sku) {
            return Some(Offer {
                sku,
                cents,
                contents: Pack(qty),
            });
        }
        let (cents, contents) = match sku {
            "276-2172" => {
                let mut words = label.split_whitespace();
                let links = usize::from(words.next()?.parse::<u16>().ok()?);
                if links == 0
                    || !matches!(
                        words.next()?.to_ascii_lowercase().as_str(),
                        "link" | "links"
                    )
                {
                    return None;
                }
                (
                    3089,
                    Chain {
                        links,
                        per_pack: 140,
                    },
                )
            }
            "276-1149" => (1119, stock(thousandths(label)?, 12000, 4)?),
            "276-7465" => (1899, stock(thousandths(label)?, 24000, 2)?),
            "276-6484" | "276-2289" => {
                let channel = sku == "276-2289";
                let prefix = if channel { "1x2x1x" } else { "1x1x" };
                let size = label.to_ascii_lowercase().replace(' ', "");
                let holes = size
                    .strip_prefix(prefix)?
                    .split(|c: char| c.is_ascii_alphabetic() || c == '(')
                    .next()?
                    .parse()
                    .ok()?;
                (if channel { 4469 } else { 2979 }, stock(holes, 35, 6)?)
            }
            "276-3441" | "276-6340" | "275-1066" => {
                let hs = sku == "276-3441";
                let (slot, per_kit) = match label.split('"').next()?.trim() {
                    "1/16" | "0.0625" if hs => (1, 30),
                    "1/8" | "0.125" => (2, if hs { 20 } else { 10 }),
                    "1/4" | "0.25" => (4, 10),
                    "3/8" | "0.375" if !hs => (6, 10),
                    "1/2" | "0.5" => (8, 10),
                    _ => return None,
                };
                (if hs { 1225 } else { 629 }, Kit { slot, per_kit })
            }
            "276-3881" => {
                let name = label.to_ascii_lowercase();
                let slot = if name.contains("free spinning") {
                    0
                } else if name.contains("gear shaft insert") {
                    1
                } else {
                    return None;
                };
                (1225, Kit { slot, per_kit: 8 })
            }
            _ => {
                let slot = sku.strip_prefix("276-2169-")?.parse().ok()?;
                return Some(Offer {
                    sku: "276-2169",
                    cents: 1599,
                    contents: Kit {
                        slot,
                        per_kit: if slot == 4 { 2 } else { 4 },
                    },
                });
            }
        };
        Some(Offer {
            sku,
            cents,
            contents,
        })
    }
}

fn stock(cut: u32, length: u32, per_pack: usize) -> Option<Contents> {
    (cut > 0 && cut <= length).then_some(Contents::Stock {
        cut,
        length,
        per_pack,
    })
}

fn thousandths(label: &str) -> Option<u32> {
    let (size, _) = label.split_once('"')?;
    let (whole, frac) = size.trim().split_once('.').unwrap_or((size.trim(), ""));
    if frac.len() > 3 || !frac.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    format!("{whole}{frac:0<3}").parse().ok()
}

fn standoff(label: &str) -> Option<&'static str> {
    Some(match label.split_once('"')?.0.trim() {
        "1/4" | "0.25" => "275-1013",
        "1/2" | "0.5" => "275-1014",
        "3/4" | "0.75" => "275-1015",
        "1" => "275-1016",
        "1.5" | "1-1/2" => "275-1017",
        "2" => "275-1018",
        "2.5" | "2-1/2" => "275-1019",
        "3" => "275-1020",
        "4" => "275-1021",
        "5" => "275-1022",
        "6" => "275-1023",
        _ => return None,
    })
}
