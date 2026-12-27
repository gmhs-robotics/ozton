# GPUI wgpu backend for Ozton Hub

Based on [gpui_renderer_wgpu 0.3.0](https://crates.io/crates/gpui_renderer_wgpu/0.3.0), licensed under Apache 2.0. The Hub workspace patches only this crate. Keep its version and wgpu dependency aligned with the GPUI platform crates.

Ozton adds `src/shared_texture.rs`, exports it in `src/gpui_renderer_wgpu.rs` and extends `src/wgpu_atlas.rs` to observe device creation and recovery and import a dedicated texture when painting. The scope of an import is one synchronous `Window::paint_image` call. Each render target owns a unique image key for its lifetime. The worker submits the resolved BGRA texture on GPUI's queue before publishing the frame.

The local patch omits the upstream unit tests and their development dependencies. The renderer features remain compatible with GPUI.

When updating GPUI, check that image atlas lookup still happens synchronously, that dedicated tiles still use the supplied texture dimensions, and that windows still share the event thread's graphics context. Smoke-test playback, split panes, resizing and closing tabs.
