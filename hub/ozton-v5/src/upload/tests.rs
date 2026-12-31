use vex_v5_serial::{
    CheckHeader, ConnectionType,
    protocol::{
        Decode, Encode, REPLY_HEADER, VEX_CRC16,
        cdc2::{Cdc2Ack, ecmds::*},
    },
};

use super::*;

const SLOT: &str = "slot_2.bin";
const BASE: &str = "slot_2.base.bin";
const INI: &str = "slot_2.ini";

#[derive(Default)]
struct Brain {
    metadata: Vec<String>,
    ini_crc: Option<u32>,
    base_crc: Option<u32>,
    writes: Vec<(String, u32, Vec<u8>)>,
    actions: Vec<u8>,
    links: Vec<String>,
    reply: Vec<u8>,
    lose_exit: bool,
    controller: bool,
}

fn name(bytes: &[u8]) -> String {
    String::from_utf8(bytes.iter().copied().take_while(|&v| v != 0).collect()).unwrap()
}

impl Connection for Brain {
    type Error = SerialError;

    fn connection_type(&self) -> ConnectionType {
        if self.controller {
            ConnectionType::Controller
        } else {
            ConnectionType::Wired
        }
    }

    async fn send(&mut self, packet: impl Encode) -> Result<(), SerialError> {
        let mut bytes = vec![0; packet.size()];
        packet.encode(&mut bytes);
        let [_, _, _, _, command, operation, length, rest @ ..] = bytes.as_slice() else {
            return Err(SerialError::Timeout);
        };
        let payload = &rest[..usize::from(*length)];
        let mut response = Vec::new();
        let mut ack = Cdc2Ack::Ack;
        match *operation {
            FILE_GET_INFO => {
                let file = name(&payload[2..]);
                let crc = match file.as_str() {
                    INI => self.ini_crc,
                    BASE => self.base_crc,
                    _ => unreachable!("cargo-v5 does not probe the slot executable"),
                };
                self.metadata.push(file);
                if let Some(crc) = crc {
                    response = vec![0; 25];
                    response[9..13].copy_from_slice(&crc.to_le_bytes());
                } else {
                    ack = Cdc2Ack::NackProgramFile;
                }
            }
            FILE_INIT => {
                self.writes.push((
                    name(&payload[28..]),
                    u32::from_le_bytes(payload[8..12].try_into().unwrap()),
                    Vec::new(),
                ));
                response = vec![0; 10];
                response[0] = 64;
            }
            FILE_LINK => self.links.push(name(&payload[2..])),
            FILE_WRITE => {
                let (_, address, data) = self.writes.last_mut().unwrap();
                assert_eq!(payload[..4], (*address + data.len() as u32).to_le_bytes());
                data.extend_from_slice(&payload[4..]);
            }
            FILE_EXIT => self.actions.push(payload[0]),
            _ => unreachable!("unexpected operation {operation}, including slot erase"),
        }
        self.reply = REPLY_HEADER.to_vec();
        self.reply
            .extend([*command, (response.len() + 4) as u8, *operation, ack as u8]);
        self.reply.extend(response);
        self.reply
            .extend(VEX_CRC16.checksum(&self.reply).to_be_bytes());
        Ok(())
    }

    async fn recv<P: Decode + CheckHeader>(&mut self, timeout: Duration) -> Result<P, SerialError> {
        if self.reply[4] == FILE_EXIT {
            assert_eq!(timeout, Duration::from_secs(30));
            if self.lose_exit {
                return Err(SerialError::Timeout);
            }
        }
        Ok(P::decode(&mut self.reply.as_slice())?)
    }

    async fn read_user(&mut self, _: &mut [u8]) -> Result<usize, SerialError> {
        Err(SerialError::Timeout)
    }

    async fn write_user(&mut self, _: &[u8]) -> Result<usize, SerialError> {
        Err(SerialError::Timeout)
    }
}

fn options() -> UploadOptions {
    UploadOptions {
        metadata: V5Metadata {
            slot: 2,
            upload_strategy: UploadStrategy::Differential,
            ..V5Metadata::default()
        },
        after: AfterUpload::Run,
        cold: false,
    }
}

#[tokio::test]
async fn cold_then_patch_matches_cargo_v5_even_when_patch_is_larger() -> V5Result<()> {
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("firmware.bin");
    let old = b"firmware";
    let new = b"next";
    std::fs::write(&path, old)?;
    let opts = options();
    let mut brain = Brain::default();
    let ini = opts.metadata.format_ini()?;
    let compressed = gzip_compress(old)?;
    let crc = VEX_CRC32.checksum(&compressed);
    assert_eq!(
        upload_to(&mut brain, &path, &opts, &mut |_| {}).await?,
        (ini.len() + compressed.len() + 4, false)
    );
    assert_eq!(brain.metadata, [INI]);
    assert_eq!(brain.writes.len(), 3);
    assert_eq!(brain.writes[0].0, INI);
    assert_eq!(&brain.writes[0].2[..ini.len()], ini.as_bytes());
    assert_eq!(brain.writes[1].0, BASE);
    assert_eq!(brain.writes[1].1, USER_PROGRAM_LOAD_ADDR);
    assert_eq!(&brain.writes[1].2[..compressed.len()], compressed);
    assert_eq!(
        brain.writes[2],
        (
            SLOT.to_owned(),
            DIFF_LOAD_ADDR,
            0xB2DF_u32.to_le_bytes().to_vec()
        )
    );
    assert_eq!(brain.links, [BASE]);
    assert_eq!(
        brain.actions,
        [
            FileExitAction::DoNothing as u8,
            FileExitAction::DoNothing as u8,
            FileExitAction::RunProgram as u8
        ]
    );
    let cached = std::fs::read(dir.path().join(BASE))?;
    assert_eq!(cached, [old.as_slice(), &crc.to_le_bytes()].concat());
    std::fs::write(&path, new)?;
    let mut brain = Brain {
        controller: true,
        ini_crc: Some(VEX_CRC32.checksum(ini.as_bytes())),
        base_crc: Some(crc),
        ..Brain::default()
    };
    let patch = gzip_compress(&build_patch(old, new)?)?;
    assert!(patch.len() > gzip_compress(new)?.len());
    assert_eq!(
        upload_to(&mut brain, &path, &opts, &mut |_| {}).await?,
        (patch.len(), true)
    );
    assert_eq!(brain.metadata, [INI, BASE]);
    assert_eq!(brain.writes.len(), 1);
    assert_eq!(brain.writes[0].0, SLOT);
    assert_eq!(&brain.writes[0].2[..patch.len()], patch);
    assert_eq!(brain.links, [BASE]);
    assert_eq!(std::fs::read(dir.path().join(BASE))?, cached);
    Ok(())
}

#[tokio::test]
async fn stale_or_forced_base_overwrites_without_erasing_slot() -> V5Result<()> {
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("firmware.bin");
    std::fs::write(&path, b"firmware")?;
    for cold in [false, true] {
        let mut opts = options();
        opts.cold = cold;
        opts.metadata.compress = false;
        let mut brain = Brain {
            ini_crc: Some(VEX_CRC32.checksum(opts.metadata.format_ini()?.as_bytes())),
            base_crc: Some(1),
            ..Brain::default()
        };
        std::fs::write(dir.path().join(BASE), b"old base\0\0\0\0")?;
        assert_eq!(
            upload_to(&mut brain, &path, &opts, &mut |_| {}).await?,
            (12, false)
        );
        assert_eq!(brain.metadata.contains(&BASE.to_owned()), !cold);
        assert_eq!(brain.writes[0].2, b"firmware");
        assert_eq!(brain.links, [BASE]);
    }
    Ok(())
}

#[tokio::test]
async fn monolith_does_not_repeat_a_lost_exit() -> V5Result<()> {
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("firmware.bin");
    std::fs::write(&path, [42; 129])?;
    let mut opts = options();
    opts.metadata.upload_strategy = UploadStrategy::Monolith;
    opts.metadata.compress = false;
    let mut brain = Brain {
        lose_exit: true,
        ini_crc: Some(VEX_CRC32.checksum(opts.metadata.format_ini()?.as_bytes())),
        ..Brain::default()
    };
    let mut progress = Vec::new();
    let result = upload_to(&mut brain, &path, &opts, &mut |event| {
        progress.push(event.bytes_sent);
    })
    .await;
    assert!(matches!(result, Err(V5Error::Serial(SerialError::Timeout))));
    assert_eq!(brain.actions, [FileExitAction::RunProgram as u8]);
    assert_eq!(brain.writes[0].0, SLOT);
    assert_eq!(brain.writes[0].2.len(), 132);
    assert_eq!(progress, [0, 64, 128, 129]);
    assert!(brain.links.is_empty());
    Ok(())
}

#[tokio::test]
async fn cancelled_upload_does_not_open_a_device() {
    let cancel = CancellationToken::new();
    cancel.cancel();
    assert!(matches!(
        upload_program(
            Some("missing"),
            Path::new("missing"),
            &options(),
            Some(cancel),
            |_| {}
        )
        .await,
        Err(V5Error::Cancelled)
    ));
}
