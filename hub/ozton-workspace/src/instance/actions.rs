use super::*;
use crate::{Request, WorkspaceError};

pub enum Action {
    Project(PathBuf),
    Recording(PathBuf),
    Seek(f64),
    Field(crate::field::Action),
}

pub struct PendingAction {
    pub action: Action,
    pub reply: mpsc::Sender<bool>,
}

pub(super) fn submit(
    request: Request,
    sender: &mpsc::Sender<Event>,
) -> Result<Value, WorkspaceError> {
    let tool = crate::commands::tools()
        .find_map(|(name, tool)| (request.name == name).then_some(tool))
        .ok_or("Unknown desktop action")?;
    let args = (tool.decode)(request.arguments)?;
    let action = match request.name.as_str() {
        "hub_open_project" => {
            let path = PathBuf::from(
                args["directory"]
                    .as_str()
                    .ok_or("Expected project directory")?,
            );
            if !path.is_dir() {
                return Err("Project directory does not exist".into());
            }
            Action::Project(path)
        }
        "hub_open_recording" => {
            let path = PathBuf::from(args["log"].as_str().ok_or("Expected recording path")?);
            if !path.is_file() {
                return Err("Recording does not exist".into());
            }
            Action::Recording(path)
        }
        "hub_field" => Action::Field(serde_json::from_value(args["action"].clone())?),
        "hub_seek_replay" => Action::Seek(args["time_s"].as_f64().ok_or("Expected seconds")?),
        _ => return Err("Unknown Hub action".into()),
    };
    let (reply, answer) = mpsc::channel();
    sender
        .send(Event::Action(PendingAction { action, reply }))
        .map_err(|_| "Hub closed")?;
    if !answer.recv().map_err(|_| "Hub closed")? {
        return Err("Hub could not accept this action in the current workspace".into());
    }
    Ok(json!({"schema_version":1,"command":request.name,"result":{"accepted":true}}))
}
