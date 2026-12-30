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

#[derive(Default)]
struct Brain {
    old_patch: bool,
    new_base: bool,
    linked: bool,
    finalized: bool,
    lose_start_ack: bool,
    cancel: CancellationToken,
    cancel_after_base: bool,
    ignore_erase: bool,
    interrupt_at: Option<usize>,
    commands: usize,
    reply: Vec<u8>,
}

impl Brain {
    async fn upload(&mut self) -> V5Result<usize> {
        let cancel = self.cancel.clone();
        replace_base(
            self,
            SLOT,
            BASE,
            Some(b"firmware"),
            FileExitAction::RunProgram,
            Some(&cancel),
            &mut |_| {},
        )
        .await
    }
}

impl Connection for Brain {
    type Error = SerialError;

    fn connection_type(&self) -> ConnectionType {
        ConnectionType::Controller
    }

    async fn send(&mut self, packet: impl Encode) -> Result<(), SerialError> {
        let mut bytes = vec![0; packet.size()];
        packet.encode(&mut bytes);
        // These small test packets all have a one-byte payload length.
        let [_, _, _, _, command, operation, length, rest @ ..] = bytes.as_slice() else {
            return Err(SerialError::Timeout);
        };
        let payload = &rest[..usize::from(*length)];
        let mut ack = Cdc2Ack::Ack;
        let mut response = Vec::new();
        self.commands += 1;
        if self.interrupt_at == Some(self.commands) {
            ack = Cdc2Ack::NackUninitializedTransfer;
        } else {
            match *operation {
                FILE_ERASE => {
                    assert!(payload[2..].starts_with(b"slot_2.bin\0"));
                    if !self.old_patch {
                        ack = Cdc2Ack::NackProgramFile;
                    } else if !self.ignore_erase {
                        self.old_patch = false;
                    }
                }
                FILE_GET_INFO => {
                    assert!(payload[2..].starts_with(b"slot_2.bin\0"));
                    if self.old_patch {
                        response = vec![0; 25];
                        response[0] = 1;
                    } else {
                        response.push(0xff);
                    }
                }
                FILE_INIT => {
                    let name = if self.new_base { SLOT } else { BASE };
                    assert!(payload[28..].starts_with(name.as_bytes()));
                    response = vec![0; 10];
                    response[0] = 64;
                }
                FILE_LINK => {
                    assert!(self.new_base);
                    assert!(payload[2..].starts_with(BASE.as_bytes()));
                    self.linked = true;
                }
                FILE_WRITE if self.new_base => {
                    assert!(self.linked);
                    assert_eq!(&payload[4..], DUMMY_PATCH_HEADER.to_le_bytes());
                }
                FILE_WRITE => assert_eq!(&payload[4..], b"firmware"),
                FILE_EXIT if self.new_base => {
                    assert_eq!(payload, [FileExitAction::RunProgram as u8]);
                    self.finalized = true;
                }
                FILE_EXIT => {
                    assert_eq!(payload, [FileExitAction::DoNothing as u8]);
                    self.new_base = true;
                    if self.cancel_after_base {
                        self.cancel.cancel();
                    }
                }
                _ => return Err(SerialError::Nack(Cdc2Ack::Nack)),
            }
        }
        self.reply = REPLY_HEADER.to_vec();
        self.reply
            .extend([*command, (response.len() + 4) as u8, *operation, ack as u8]);
        self.reply.extend(response);
        self.reply
            .extend(VEX_CRC16.checksum(&self.reply).to_be_bytes());
        Ok(())
    }

    async fn recv<P: Decode + CheckHeader>(&mut self, _: Duration) -> Result<P, SerialError> {
        if self.finalized && self.lose_start_ack {
            return Err(SerialError::Timeout);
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

#[tokio::test]
async fn interrupted_refresh_never_leaves_an_old_patch_on_a_new_base() -> V5Result<()> {
    let mut complete = Brain {
        old_patch: true,
        ..Brain::default()
    };
    assert_eq!(complete.upload().await?, 12);
    assert!(complete.finalized);
    for command in 1..=complete.commands {
        let mut brain = Brain {
            old_patch: true,
            interrupt_at: Some(command),
            ..Brain::default()
        };
        assert!(matches!(
            brain.upload().await,
            Err(V5Error::Nack(Cdc2Ack::NackUninitializedTransfer))
        ));
        assert!(
            !(brain.new_base && brain.old_patch),
            "interrupted at command {command}"
        );
        assert!(!brain.finalized);
    }
    Ok(())
}

#[tokio::test]
async fn stale_slot_after_erase_blocks_the_base_write() {
    let mut brain = Brain {
        old_patch: true,
        ignore_erase: true,
        ..Brain::default()
    };
    assert!(matches!(
        brain.upload().await,
        Err(V5Error::SlotStillPresent(_))
    ));
    assert!(!brain.new_base);
}

#[tokio::test]
async fn refresh_can_resume_with_no_slot_executable() -> V5Result<()> {
    let mut brain = Brain::default();
    assert_eq!(brain.upload().await?, 12);
    assert!(brain.finalized);
    Ok(())
}

#[tokio::test]
async fn cancellation_before_refresh_preserves_the_existing_slot() {
    let mut brain = Brain {
        old_patch: true,
        ..Brain::default()
    };
    brain.cancel.cancel();
    assert!(matches!(brain.upload().await, Err(V5Error::Cancelled)));
    assert_eq!(brain.commands, 0);
    assert!(brain.old_patch);
}

#[tokio::test]
async fn cancellation_after_base_transfer_leaves_no_patch_to_run() {
    let mut brain = Brain {
        old_patch: true,
        cancel_after_base: true,
        ..Brain::default()
    };
    assert!(matches!(brain.upload().await, Err(V5Error::Cancelled)));
    assert!(brain.new_base);
    assert!(!brain.old_patch);
    assert!(!brain.finalized);
}

#[tokio::test]
async fn missing_start_reply_is_never_replayed() {
    let mut brain = Brain {
        lose_start_ack: true,
        ..Default::default()
    };
    let result = brain.upload().await;
    assert!(matches!(result, Err(V5Error::StartUnconfirmed(_))));
    assert!(brain.finalized);
    assert_eq!(brain.commands, 9);
    assert!(!result.is_err_and(|error| error.is_retryable()));
}

#[tokio::test]
async fn verified_base_retry_replaces_only_the_linked_executable() -> V5Result<()> {
    let mut brain = Brain {
        new_base: true,
        old_patch: true,
        ..Default::default()
    };
    let bytes = replace_base(
        &mut brain,
        SLOT,
        BASE,
        None,
        FileExitAction::RunProgram,
        None,
        &mut |_| {},
    )
    .await?;
    assert_eq!(bytes, 4);
    assert!(!brain.old_patch);
    assert!(brain.linked && brain.finalized);
    Ok(())
}
