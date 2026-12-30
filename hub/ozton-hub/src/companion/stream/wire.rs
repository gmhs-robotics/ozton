//! One compression dictionary per live stream. A sync flush makes every
//! complete snapshot available immediately, including the initial geometry.
use std::io::{self, Write};

use axum::http::{header, HeaderMap};
use flate2::{write::GzEncoder, Compression};

use super::subscription::Subscription;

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
    pub(super) subscription: Subscription,
    pub(super) mesh: Option<String>,
}

impl Wire {
    pub(super) fn new(gzip: bool, subscription: Subscription) -> Self {
        Self {
            encoder: gzip.then(|| GzEncoder::new(Vec::new(), Compression::fast())),
            subscription,
            mesh: None,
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
        self.send(&info, scene.records())
    }

    pub(super) fn send(&mut self, metadata: &[u8], data: &[u8]) -> io::Result<Vec<u8>> {
        if data.len() > 48 * 1024 * 1024 || metadata.len() > 1_048_576 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "oversized companion frame",
            ));
        }
        let Some(writer) = &mut self.encoder else {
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
        let mut wire = Wire::new(true, Subscription::Telemetry);
        let bytes = [
            wire.telemetry(&scene, "stream", 2).unwrap(),
            wire.finish().unwrap(),
        ]
        .concat();
        let (meta, payload) = super::super::tests::read_packet(&mut GzDecoder::new(&bytes[..]));
        assert_eq!(meta["ozlog"], 5);
        assert_eq!(payload, records);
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
        let mut encoder = Wire::new(true, Subscription::Legacy);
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
