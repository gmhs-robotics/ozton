//! One compression dictionary per live stream. A sync flush makes every
//! complete snapshot available immediately, including the initial geometry.
use std::io::{self, Write};

use axum::http::{header, HeaderMap};
use flate2::{write::GzEncoder, Compression};

pub(super) const MAX_PAYLOAD: usize = 48 * 1024 * 1024;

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
pub(super) struct Wire {
    encoder: Option<GzEncoder<Vec<u8>>>,
}

impl Wire {
    pub(super) fn new(gzip: bool) -> Self {
        Self {
            encoder: gzip.then(|| GzEncoder::new(Vec::new(), Compression::fast())),
        }
    }

    pub(super) fn telemetry(
        &mut self,
        scene: &ozton_simulator::protocol::LiveScene,
        stream: &str,
        sequence: u64,
    ) -> io::Result<Vec<u8>> {
        let info = serde_json::to_vec(&serde_json::json!({
            "stream": stream, "sequence": sequence, "ozlog": ozton_log::SCHEMA
        }))?;
        self.send(&info, &[scene.records()])
    }

    pub(super) fn send(&mut self, metadata: &[u8], parts: &[&[u8]]) -> io::Result<Vec<u8>> {
        let size: usize = parts.iter().map(|part| part.len()).sum();
        if size > MAX_PAYLOAD || metadata.len() > 1_048_576 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "oversized companion frame",
            ));
        }
        self.packet(metadata, parts, size)
    }

    pub(super) fn event(metadata: &[u8]) -> io::Result<Vec<u8>> {
        Self::default().packet(metadata, &[], 0)
    }

    fn packet(&mut self, metadata: &[u8], parts: &[&[u8]], size: usize) -> io::Result<Vec<u8>> {
        let write = |writer: &mut dyn Write| -> io::Result<()> {
            writer.write_all(&(metadata.len() as u32).to_be_bytes())?;
            writer.write_all(&(size as u32).to_be_bytes())?;
            writer.write_all(metadata)?;
            for part in parts {
                writer.write_all(part)?;
            }
            Ok(())
        };
        if let Some(encoder) = &mut self.encoder {
            write(encoder)?;
            encoder.flush()?;
            Ok(std::mem::take(encoder.get_mut()))
        } else {
            let mut plain = Vec::with_capacity(8 + metadata.len() + size);
            write(&mut plain)?;
            Ok(plain)
        }
    }

    pub(super) fn finish(self) -> Option<Vec<u8>> {
        self.encoder?.finish().ok()
    }
}

#[cfg(test)]
mod tests {
    use std::io::Read;

    use flate2::read::GzDecoder;

    use super::*;

    #[test]
    fn telemetry_forwards_the_exact_simulator_records_without_render_data() {
        use ozton_simulator::protocol::{LiveScene, TruthSnapshot};
        let records =
            LiveScene::encode(TruthSnapshot::default(), &[], &Default::default()).unwrap();
        let scene = LiveScene::decode(&records).unwrap();
        let mut wire = Wire::new(true);
        let bytes = [
            wire.telemetry(&scene, "stream", 2).unwrap(),
            wire.finish().unwrap(),
        ]
        .concat();
        let (meta, payload) = super::super::tests::read_packet(&mut GzDecoder::new(&bytes[..]));
        assert_eq!(meta["ozlog"], ozton_log::SCHEMA);
        assert_eq!(payload, records);
    }

    #[test]
    fn rejects_oversized_payload_before_writing_any_section() {
        let chunk = vec![0; 1024 * 1024];
        let mut parts = vec![chunk.as_slice(); MAX_PAYLOAD / chunk.len()];
        parts.push(&[1]);
        for gzip in [false, true] {
            let mut wire = Wire::new(gzip);
            assert_eq!(
                wire.send(b"{}", &parts).unwrap_err().kind(),
                io::ErrorKind::InvalidData
            );
        }
    }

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
        let a = encoder.send(b"{}", &[&body]).unwrap();
        let b = encoder.send(b"{}", &[&body]).unwrap();
        assert!(b.len() < a.len());
        let bytes = [a, b, encoder.finish().unwrap()].concat();
        let mut plain = vec![];
        GzDecoder::new(&bytes[..]).read_to_end(&mut plain).unwrap();
        let mut reader = plain.as_slice();
        for _ in 0..2 {
            let (info, payload) = super::super::tests::read_packet(&mut reader);
            assert_eq!(info, serde_json::json!({}));
            assert_eq!(payload, body);
        }
        assert!(reader.is_empty());
    }
}
