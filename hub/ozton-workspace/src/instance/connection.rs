use super::*;
use crate::WorkspaceError;

pub struct Connection {
    reader: BufReader<UnixStream>,
}

impl Connection {
    fn new(stream: UnixStream) -> io::Result<Self> {
        stream.set_write_timeout(Some(Duration::from_secs(5)))?;
        Ok(Self {
            reader: BufReader::new(stream),
        })
    }

    pub fn connect(
        client: &str,
        read_only: bool,
        standalone: bool,
    ) -> Result<Option<Self>, WorkspaceError> {
        let stream = match UnixStream::connect(socket_path()) {
            Ok(stream) => stream,
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::NotFound | io::ErrorKind::ConnectionRefused
                ) =>
            {
                return Ok(None)
            }
            Err(e) => return Err(e.into()),
        };
        let mut connection = Self::new(stream)?;
        connection.request(
            json!({"op":"connect","client":client,"read_only":read_only,"standalone":standalone}),
        )?;
        Ok(Some(connection))
    }

    fn request(&mut self, message: Value) -> Result<Value, WorkspaceError> {
        let stream = self.reader.get_mut();
        // Simulations may take much longer than the approval handshake.
        stream.set_read_timeout((message["op"] != "execute").then_some(Duration::from_secs(65)))?;
        send(stream, &message)?;
        let mut line = String::new();
        if self.reader.read_line(&mut line)? == 0 {
            return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "Hub disconnected").into());
        }
        let mut response: Value = serde_json::from_str(&line)?;
        if response["ok"] != true {
            return Err(response["error"]
                .as_str()
                .unwrap_or("Hub request failed")
                .into());
        }
        Ok(response["result"].take())
    }

    pub fn execute(&mut self, request: crate::Request) -> Result<Value, WorkspaceError> {
        self.request(json!({"op":"execute","request":request}))
    }
}

pub(super) fn forward(paths: &[PathBuf]) -> io::Result<()> {
    let deadline = std::time::Instant::now() + Duration::from_secs(3);
    loop {
        match UnixStream::connect(socket_path()) {
            Ok(stream) => {
                Connection::new(stream)?
                    .request(json!({"op":"open","paths":paths}))
                    .map_err(io::Error::other)?;
                return Ok(());
            }
            Err(e) if std::time::Instant::now() >= deadline => return Err(e),
            Err(_) => thread::sleep(Duration::from_millis(30)),
        }
    }
}
