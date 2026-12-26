use super::*;

pub fn upload(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    log: impl FnMut(&str) + Send,
) -> Result<Artifact, String> {
    upload_with_after(root, id, slot, cold, "none", log)
}

pub fn upload_with_after(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    after: &str,
    log: impl FnMut(&str) + Send,
) -> Result<Artifact, String> {
    upload_with_events(root, id, slot, cold, after, None, |_| {}, log)
}

#[allow(clippy::too_many_arguments)]
pub fn upload_with_events(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    after: &str,
    cancel: Option<Arc<AtomicBool>>,
    on_event: impl FnMut(UploadEvent) + Send,
    log: impl FnMut(&str) + Send,
) -> Result<Artifact, String> {
    upload_to_with_events(root, id, slot, cold, after, None, cancel, on_event, log)
}

#[allow(clippy::too_many_arguments)]
pub fn upload_to_with_events(
    root: &Path,
    id: &str,
    slot: u8,
    cold: bool,
    after: &str,
    port: Option<&str>,
    cancel: Option<Arc<AtomicBool>>,
    mut on_event: impl FnMut(UploadEvent) + Send,
    mut log: impl FnMut(&str) + Send,
) -> Result<Artifact, String> {
    if !(1..=8).contains(&slot) {
        return Err("Slot must be 1–8".into());
    }
    let after_action = match after {
        "none" => AfterUpload::None,
        "run" => AfterUpload::Run,
        "screen" => AfterUpload::ShowScreen,
        _ => return Err("Invalid after-upload action".into()),
    };
    let root = root.canonicalize().map_err(|e| e.to_string())?;
    let _guard = upload_lock()?;
    let a = verify(&root, id)?;
    let artifact_dir = directory(&root, id)?;
    let transfer_dir = root.join(".ozton/transfer");
    fs::create_dir_all(&transfer_dir).map_err(|e| e.to_string())?;
    let bytes = fs::read(artifact_dir.join("firmware.bin")).map_err(|e| e.to_string())?;
    if hash(&bytes) != a.sha256 {
        return Err("Firmware changed after verification".into());
    }
    let transfer_bin = transfer_dir.join("firmware.bin");
    fs::write(&transfer_bin, &bytes).map_err(|e| e.to_string())?;

    let meta = V5Metadata {
        slot,
        name: a.firmware.name.clone(),
        description: a.firmware.description.clone(),
        icon: ProgramIcon::from_slug(&a.firmware.icon),
        program_type: "vexide".to_owned(),
        compress: a.firmware.compress,
        upload_strategy: if a.firmware.differential {
            UploadStrategy::Differential
        } else {
            UploadStrategy::Monolith
        },
    };
    let opts = UploadOptions {
        metadata: meta,
        after: after_action,
        cold,
        retries: 2,
    };

    log(&format!("Uploading staged {} to slot {slot}", a.id));
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|e| e.to_string())?;
    let summary = rt
        .block_on(ozton_v5::upload_program(
            port,
            &transfer_bin,
            &opts,
            cancel,
            |ev| {
                if let Some(note) = &ev.note {
                    log(note);
                }
                on_event(ev);
            },
        ))
        .map_err(|e| e.to_string())?;

    log(&format!(
        "Upload complete ({} bytes in {:.1}s on {}{})",
        summary.bytes_uploaded,
        summary.elapsed.as_secs_f64(),
        summary.port,
        if after_action == AfterUpload::Run {
            "; program started"
        } else {
            ""
        }
    ));
    Ok(a)
}

pub fn run_slot(slot: u8) -> Result<String, String> {
    run_slot_on(None, slot)
}

pub fn run_slot_on(port: Option<&str>, slot: u8) -> Result<String, String> {
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|e| e.to_string())?;
    rt.block_on(ozton_v5::run_slot_over_usb(port, slot))
        .map_err(|e| e.to_string())
}

pub fn stop_slot(slot: u8) -> Result<String, String> {
    stop_slot_on(None, slot)
}

pub fn stop_slot_on(port: Option<&str>, slot: u8) -> Result<String, String> {
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|e| e.to_string())?;
    rt.block_on(ozton_v5::stop_slot_over_usb(port, slot))
        .map_err(|e| e.to_string())
}

pub fn erase_slot(slot: u8) -> Result<String, String> {
    erase_slot_on(None, slot)
}

pub fn erase_slot_on(port: Option<&str>, slot: u8) -> Result<String, String> {
    let _guard = upload_lock()?;
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .map_err(|e| e.to_string())?;
    rt.block_on(ozton_v5::erase_slot_over_usb(port, slot))
        .map_err(|e| e.to_string())
}
