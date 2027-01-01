//! One live Controller port for binary stdout and field control.
use std::{io, time::Duration};

use tokio::{
    io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt},
    time::{Instant, timeout, timeout_at},
};
use tokio_serial::SerialStream;
use vex_v5_serial::{
    protocol::{
        Decode, DecodeError, DecodeErrorKind, Encode, REPLY_HEADER, VEX_CRC16, VarU16,
        cdc::cmds::{CON_CDC, USER_CDC},
        cdc2::{
            Cdc2Ack,
            controller::{CompetitionControlPacket, UserDataPacket, UserDataPayload},
            ecmds::{CON_COMP_CTRL, USER_READ},
        },
    },
    serial::{SerialError, V5_SERIAL_BAUDRATE},
};

const READ_TIMEOUT: Duration = Duration::from_millis(900);
const CONTROL_TIMEOUT: Duration = Duration::from_millis(250);
const POLL: Duration = Duration::from_millis(20);

type Result<T> = std::result::Result<T, SerialError>;

pub struct Controller<S = SerialStream> {
    port: S,
    buffer: Vec<u8>,
    deadline: Option<Instant>,
    queued: Option<Result<Vec<u8>>>,
}

impl Controller {
    pub fn open(port: &str) -> Result<Self> {
        let settings = tokio_serial::new(port, V5_SERIAL_BAUDRATE).timeout(READ_TIMEOUT);
        Ok(Self::new(SerialStream::open(&settings)?))
    }
}

enum Reply {
    Data(Result<Vec<u8>>),
    Control(Result<()>),
}

impl<S: AsyncRead + AsyncWrite + Unpin> Controller<S> {
    fn new(port: S) -> Self {
        Self {
            port,
            buffer: Vec::new(),
            deadline: None,
            queued: None,
        }
    }

    async fn send(&mut self, packet: impl Encode) -> Result<()> {
        let mut bytes = vec![0; packet.size()];
        packet.encode(&mut bytes);
        self.port.write_all(&bytes).await?;
        self.port.flush().await?;
        Ok(())
    }

    /// Yield periodically for operator input without cancelling a FIFO request.
    pub async fn poll_user(&mut self) -> Result<Option<Vec<u8>>> {
        if let Some(data) = self.queued.take() {
            return data.map(Some);
        }
        let deadline = if let Some(deadline) = self.deadline {
            deadline
        } else {
            let packet = UserDataPacket::new(UserDataPayload {
                channel: 1,
                write: None,
            });
            // A stalled USB write must not block a pending disable indefinitely.
            // After a partial write the stream cannot safely retry the packet.
            timeout(Duration::from_millis(120), self.send(packet))
                .await
                .map_err(|_| {
                    io::Error::new(io::ErrorKind::TimedOut, "Controller USB write timed out")
                })??;
            *self.deadline.insert(Instant::now() + READ_TIMEOUT)
        };
        let until = deadline.min(Instant::now() + POLL);
        loop {
            match timeout_at(until, self.receive()).await {
                Ok(Ok(Reply::Control(_))) => continue,
                Ok(Ok(Reply::Data(data))) => {
                    self.deadline = None;
                    return data.map(Some);
                }
                Ok(Err(error)) => return Err(error),
                Err(_) if until < deadline => return Ok(None),
                Err(_) => {
                    self.deadline = None;
                    // A truncated packet must not absorb the next request's reply.
                    if !self.buffer.is_empty() {
                        self.buffer.clear();
                        return Err(
                            DecodeError::new::<Reply>(DecodeErrorKind::UnexpectedEnd).into()
                        );
                    }
                    return Err(SerialError::Timeout);
                }
            }
        }
    }

    /// Send exactly once. A pending stdout reply may arrive before the ACK.
    pub async fn control(&mut self, packet: CompetitionControlPacket) -> Result<()> {
        timeout(CONTROL_TIMEOUT, async {
            self.send(packet).await?;
            loop {
                match self.receive().await? {
                    Reply::Control(result) => return result,
                    Reply::Data(data) => {
                        if self.deadline.take().is_some() {
                            self.queued = Some(data);
                        }
                    }
                }
            }
        })
        .await
        .map_err(|_| SerialError::Timeout)?
    }

    async fn receive(&mut self) -> Result<Reply> {
        loop {
            if let Some(reply) = take_reply(&mut self.buffer) {
                return Ok(reply);
            }
            // read is cancellation-safe. read_exact would lose the first part
            // of a split reply when a field command interrupts the wait.
            let mut chunk = [0; 512];
            let count = self.port.read(&mut chunk).await?;
            if count == 0 {
                return Err(io::Error::from(io::ErrorKind::UnexpectedEof).into());
            }
            self.buffer.extend_from_slice(&chunk[..count]);
        }
    }
}

fn take_reply(buffer: &mut Vec<u8>) -> Option<Reply> {
    loop {
        let skip = buffer
            .windows(2)
            .position(|pair| pair == REPLY_HEADER)
            .unwrap_or_else(|| buffer.len().saturating_sub(1));
        buffer.drain(..skip);
        let [_, _, command, rest @ ..] = buffer.as_slice() else {
            return None;
        };
        let mut body = rest;
        let size = usize::from(VarU16::decode(&mut body).ok()?.into_inner());
        // ecmd, ack, channel, up to 224 FIFO bytes, CRC16.
        if !matches!(
            (*command, *body.first()?, size),
            (USER_CDC, USER_READ, 4..=229) | (CON_CDC, CON_COMP_CTRL, 4)
        ) {
            buffer.remove(0);
            continue;
        }
        let offset = buffer.len() - body.len();
        let end = offset + size;
        let packet = buffer.get(..end)?;
        let data = payload(packet, offset);
        let reply = if *command == USER_CDC {
            Reply::Data(data.and_then(|mut bytes| {
                let _channel = u8::decode(&mut bytes)?;
                Ok(bytes.to_vec())
            }))
        } else {
            Reply::Control(data.map(|_| ()))
        };
        buffer.drain(..end);
        return Some(reply);
    }
}

fn payload(packet: &[u8], offset: usize) -> Result<&[u8]> {
    // vex-cdc 0.1.1 recomputes the shortest length encoding. A controller
    // can use two bytes even for a short reply. Check the actual wire bytes.
    let (bytes, checksum) = packet
        .split_last_chunk::<2>()
        .ok_or_else(|| io::Error::from(io::ErrorKind::InvalidData))?;
    let value = u16::from_be_bytes(*checksum);
    let expected = VEX_CRC16.checksum(bytes);
    if value != expected {
        return Err(
            DecodeError::new::<Reply>(DecodeErrorKind::Checksum { value, expected }).into(),
        );
    }
    let mut body = bytes
        .get(offset + 1..)
        .ok_or_else(|| io::Error::from(io::ErrorKind::InvalidData))?;
    let ack = Cdc2Ack::decode(&mut body)?;
    if ack != Cdc2Ack::Ack {
        return Err(ack.into());
    }
    Ok(body)
}

#[cfg(test)]
mod tests {
    use vex_v5_serial::protocol::cdc2::controller::{CompetitionControlPayload, MatchMode};

    use super::*;

    fn reply(command: u8, subcommand: u8, ack: u8, data: &[u8], wide: bool) -> Vec<u8> {
        let mut bytes = REPLY_HEADER.to_vec();
        bytes.push(command);
        if wide {
            bytes.push(0x80);
        }
        bytes.extend([4 + data.len() as u8, subcommand, ack]);
        bytes.extend(data);
        bytes.extend(VEX_CRC16.checksum(&bytes).to_be_bytes());
        bytes
    }

    fn disable() -> CompetitionControlPacket {
        CompetitionControlPacket::new(CompetitionControlPayload {
            match_mode: MatchMode::Disabled,
            match_time: 0,
        })
    }

    #[test]
    fn checks_actual_length_encoding_and_recovers_after_corruption() {
        for (count, wide) in [(3, false), (3, true), (224, true)] {
            let mut data = vec![1];
            data.extend([0, 255, 42]);
            data.resize(count + 1, 0xfe);
            let good = reply(USER_CDC, USER_READ, 0x76, &data, wide);
            let mut buffer = vec![0xaa, 0x55, USER_CDC, 2, USER_READ, 0x76, 0xaa];
            buffer.extend(&good);
            *buffer.last_mut().unwrap() ^= 1;
            buffer.extend(good);
            assert!(matches!(
                take_reply(&mut buffer),
                Some(Reply::Data(Err(SerialError::DecodeError(_))))
            ));
            let Some(Reply::Data(Ok(actual))) = take_reply(&mut buffer) else {
                panic!("lost valid reply")
            };
            assert_eq!(actual, data[1..]);
            assert!(buffer.is_empty());
        }
    }

    #[tokio::test(start_paused = true)]
    async fn slow_and_split_fifo_reply_survives_control_without_repolling() {
        let (port, mut peer) = tokio::io::duplex(512);
        let mut controller = Controller::new(port);
        let data = reply(USER_CDC, USER_READ, 0x76, &[1, 0xff, 0, 0xfe], true);
        peer.write_all(&data[..5]).await.unwrap();
        for _ in 0..8 {
            assert!(controller.poll_user().await.unwrap().is_none());
        }
        peer.write_all(&data[5..]).await.unwrap();
        peer.write_all(&reply(CON_CDC, CON_COMP_CTRL, 0x76, &[], false))
            .await
            .unwrap();
        controller.control(disable()).await.unwrap();
        assert_eq!(
            controller.poll_user().await.unwrap().unwrap(),
            [0xff, 0, 0xfe]
        );
        drop(controller);
        let mut requests = Vec::new();
        peer.read_to_end(&mut requests).await.unwrap();
        let read = UserDataPacket::new(UserDataPayload {
            channel: 1,
            write: None,
        });
        let mut expected = vec![0; read.size() + disable().size()];
        read.encode(&mut expected[..read.size()]);
        disable().encode(&mut expected[read.size()..]);
        assert_eq!(requests, expected);
    }

    #[tokio::test(start_paused = true)]
    async fn stalled_poll_write_is_a_transport_failure() {
        let (port, _peer) = tokio::io::duplex(1);
        let mut controller = Controller::new(port);
        assert!(
            matches!(controller.poll_user().await, Err(SerialError::IoError(error)) if error.kind() == io::ErrorKind::TimedOut)
        );
    }

    #[tokio::test(start_paused = true)]
    async fn expired_partial_reply_cannot_consume_the_next_frame() {
        let (port, mut peer) = tokio::io::duplex(512);
        let mut controller = Controller::new(port);
        let data = reply(USER_CDC, USER_READ, 0x76, &[1, 42], false);
        peer.write_all(&data[..5]).await.unwrap();
        assert!(controller.poll_user().await.unwrap().is_none());
        tokio::time::advance(READ_TIMEOUT).await;
        assert!(matches!(
            controller.poll_user().await,
            Err(SerialError::DecodeError(_))
        ));
        peer.write_all(&data).await.unwrap();
        assert_eq!(controller.poll_user().await.unwrap().unwrap(), [42]);
    }

    #[tokio::test(start_paused = true)]
    async fn control_does_not_wait_for_stdout_and_is_never_replayed() {
        let (port, mut peer) = tokio::io::duplex(512);
        let mut controller = Controller::new(port);
        assert!(controller.poll_user().await.unwrap().is_none());
        peer.write_all(&reply(CON_CDC, CON_COMP_CTRL, 0xff, &[], false))
            .await
            .unwrap();
        assert!(matches!(
            controller.control(disable()).await,
            Err(SerialError::Nack(_))
        ));
        assert!(matches!(
            controller.control(disable()).await,
            Err(SerialError::Timeout)
        ));
        peer.write_all(&reply(USER_CDC, USER_READ, 0x76, &[1, 42], false))
            .await
            .unwrap();
        assert_eq!(controller.poll_user().await.unwrap().unwrap(), [42]);
        drop(controller);
        let mut requests = Vec::new();
        peer.read_to_end(&mut requests).await.unwrap();
        assert_eq!(
            requests.len(),
            UserDataPacket::new(UserDataPayload {
                channel: 1,
                write: None
            })
            .size()
                + 2 * disable().size()
        );
    }
}
