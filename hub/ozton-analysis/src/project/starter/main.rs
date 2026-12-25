use ozton::{
    runtime::{InitResult, Runtime},
    vexide::prelude::Peripherals,
};

#[ozton::main]
async fn main(_devices: Peripherals) -> InitResult<Runtime<()>> {
    // Initialize devices here and store them in your robot state.
    Ok(Runtime::new(()))
}
