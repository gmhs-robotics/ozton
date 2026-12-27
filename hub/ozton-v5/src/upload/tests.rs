use super::*;

#[test]
fn build_patch_writes_offset_8_metadata_header() -> Result<(), V5Error> {
    let old = vec![1u8; 256];
    let mut new = old.clone();
    new[100] = 99;
    let patch = build_patch(&old, &new)?;
    let len_bytes: [u8; 4] = patch[8..12]
        .try_into()
        .map_err(|_| V5Error::PatchTooLarge(0))?;
    let old_bytes: [u8; 4] = patch[12..16]
        .try_into()
        .map_err(|_| V5Error::PatchTooLarge(0))?;
    let new_bytes: [u8; 4] = patch[16..20]
        .try_into()
        .map_err(|_| V5Error::PatchTooLarge(0))?;
    assert_eq!(
        usize::try_from(u32::from_le_bytes(len_bytes)).unwrap_or(0),
        patch.len()
    );
    assert_eq!(u32::from_le_bytes(old_bytes), 256);
    assert_eq!(u32::from_le_bytes(new_bytes), 256);
    Ok(())
}

#[test]
fn cancel_flag_aborts_immediately() {
    let flag = CancellationToken::new();
    flag.cancel();
    assert!(matches!(check_cancel(Some(&flag)), Err(V5Error::Cancelled)));
}
