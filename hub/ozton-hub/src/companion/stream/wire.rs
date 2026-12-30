//! One compression dictionary per live stream. A sync flush makes every
//! complete snapshot available immediately, including the initial geometry.
use std::io::{self, Write};

use axum::http::{header, HeaderMap};
use flate2::{write::GzEncoder, Compression};

pub(super) fn accepts_gzip(headers: &HeaderMap) -> bool {
    headers
        .get_all(header::ACCEPT_ENCODING)
        .iter()
        .filter_map(|v| v.to_str().ok())
        .flat_map(|s| s.split(','))
        .any(|item| {
            let mut parts = item.split(';');
            if !parts
                .next()
                .unwrap_or_default()
                .trim()
                .eq_ignore_ascii_case("gzip")
            {
                return false;
            }
            parts.all(|p| {
                p.split_once('=').is_some_and(|(name, value)| {
                    name.trim().eq_ignore_ascii_case("q")
                        && value.trim().parse::<f32>().is_ok_and(|q| q > 0. && q <= 1.)
                })
            })
        })
}

#[derive(Default)]
pub(super) struct Wire(Option<GzEncoder<Vec<u8>>>);

impl Wire {
    pub(super) fn new(gzip: bool) -> Self {
        Self(gzip.then(|| GzEncoder::new(Vec::new(), Compression::fast())))
    }

    pub(super) fn send(&mut self, metadata: &[u8], data: &[u8]) -> io::Result<Vec<u8>> {
        let Some(writer) = &mut self.0 else {
            return Ok(super::packet(metadata, data));
        };
        writer.write_all(&(metadata.len() as u32).to_be_bytes())?;
        writer.write_all(&(data.len() as u32).to_be_bytes())?;
        writer.write_all(metadata)?;
        writer.write_all(data)?;
        writer.flush()?;
        Ok(std::mem::take(writer.get_mut()))
    }

    pub(super) fn finish(self) -> Option<Vec<u8>> {
        self.0?.finish().ok()
    }
}

#[cfg(test)]
mod tests {
    use std::io::Read;

    use flate2::read::GzDecoder;

    use super::*;

    #[test]
    fn requires_accepted_gzip() {
        let mut headers = HeaderMap::new();
        assert!(!accepts_gzip(&headers));
        for (list, expected) in [
            ("br, deflate", false),
            ("gzip;q=0, *", false),
            ("br, GZip; q=0.8", true),
            ("gzip, deflate, br", true),
        ] {
            headers.insert(header::ACCEPT_ENCODING, list.parse().unwrap());
            assert_eq!(accepts_gzip(&headers), expected);
        }
    }

    #[test]
    fn continues_dictionary_across_independently_readable_frames() {
        let mut encoder = Wire::new(true);
        let body = (0..2560).map(|n| (n * 43) as u8).collect::<Vec<_>>();
        let a = encoder.send(b"{}", &body).unwrap();
        let b = encoder.send(b"{}", &body).unwrap();
        assert!(b.len() < a.len());
        let bytes = [a, b, encoder.finish().unwrap()].concat();
        let mut plain = vec![];
        GzDecoder::new(&bytes[..]).read_to_end(&mut plain).unwrap();
        assert_eq!(plain, super::super::packet(b"{}", &body).repeat(2));
    }
}
