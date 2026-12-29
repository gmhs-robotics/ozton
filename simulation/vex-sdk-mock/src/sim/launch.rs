use std::{
    io::{self, BufRead, IsTerminal},
    sync::OnceLock,
};

use ozton_simulator::launch::Settings;

pub(crate) fn settings() -> &'static Settings {
    static SETTINGS: OnceLock<Settings> = OnceLock::new();
    SETTINGS.get_or_init(|| {
        let stdin = io::stdin();
        if stdin.is_terminal() {
            return Settings::default();
        }
        let mut input = stdin.lock();
        if input
            .fill_buf()
            .expect("read simulator startup stream")
            .is_empty()
        {
            return Settings::default();
        }
        serde_json::from_reader(input).expect("invalid simulator startup configuration")
    })
}
