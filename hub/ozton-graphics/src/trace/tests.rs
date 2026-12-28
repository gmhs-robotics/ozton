use super::*;

#[test]
#[ignore = "requires a ray-query capable GPU"]
fn trace_motion_and_convergence() -> Result<(), Box<dyn std::error::Error>> {
    let adapter = pollster::block_on(wgpu::Instance::default().request_adapter(
        &RequestAdapterOptions {
            power_preference: PowerPreference::HighPerformance,
            ..Default::default()
        },
    ))?;
    eprintln!("Path test on {}", adapter.get_info().name);
    let mut desc = DeviceDescriptor::default();
    enable(&adapter, &mut desc);
    assert!(desc
        .required_features
        .contains(Features::EXPERIMENTAL_RAY_QUERY));
    let (d, q) = pollster::block_on(adapter.request_device(&desc))?;
    let tracer = Tracer::new(&d, TextureFormat::Bgra8Unorm);
    let texture = |format, layers, usage| {
        d.create_texture(&TextureDescriptor {
            label: None,
            size: Extent3d {
                width: 64,
                height: 64,
                depth_or_array_layers: layers,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D2,
            format,
            usage,
            view_formats: &[],
            texture_binding_view_dimension: None,
        })
    };
    let view =
        |format, layers, usage| texture(format, layers, usage).create_view(&Default::default());
    let tiles = view(TextureFormat::Rgba8Unorm, 8, TextureUsages::TEXTURE_BINDING);
    let env = view(
        TextureFormat::Rgba16Float,
        1,
        TextureUsages::TEXTURE_BINDING,
    );
    let depth = view(
        TextureFormat::Depth32Float,
        1,
        TextureUsages::RENDER_ATTACHMENT,
    );
    let target = texture(
        TextureFormat::Bgra8Unorm,
        1,
        TextureUsages::RENDER_ATTACHMENT | TextureUsages::COPY_SRC,
    );
    let output = target.create_view(&Default::default());
    let sampler = d.create_sampler(&Default::default());
    let vertices = [[-1., -1., 0.5], [1., -1., 0.5], [0., 1., 0.5]]
        .map(|p| GpuVertex::lit(p, [0., 0., -1.], [1., 0., 0., 1.], 0., 0.5));
    let mut history = History::new(&d, [64, 64]);
    let id = glam::Mat4::IDENTITY.to_cols_array_2d();
    let uniforms = Uniforms {
        view_proj: id,
        inverse_vp: id,
        viewport: [64., 64., 1., 0.],
        camera_pos: [0., 0., 0., 0.],
        world: [0., 1., 0., 0.],
        background: [0., 0., 0., 1.],
        tracing: [0, 2, 1, 1],
    };
    // The red surface faces away from the key. Only indirect paths
    // can illuminate it. Changing exposure must invalidate that history.
    for (x, exposure, samples, integrated) in [
        (0., 1., 1, true),
        (0., 1., 2, true),
        (0., 1., 2, false),
        (0.1, 1., 1, true),
        (0.1, 1., 2, true),
        (0.1, 2., 1, true),
    ] {
        let mut uniforms = uniforms;
        uniforms.world[1] = exposure;
        let instances = [Instance {
            id: 1,
            vertices: &vertices,
            indices: &[0, 1, 2],
            transform: glam::Mat4::from_translation(glam::vec3(x, 0., 0.)),
            tint: None,
        }];
        let mut encoder = d.create_command_encoder(&Default::default());
        let image = tracer.trace(
            &d,
            &q,
            &mut encoder,
            &mut history,
            Inputs {
                uniforms,
                tiles: &tiles,
                tile_sampler: &sampler,
                panorama: &env,
                world_sampler: &sampler,
                instances: &instances,
                limit: 2,
            },
        )?;
        assert_eq!(image.integrated, integrated);
        assert_eq!((image.samples, image.refining), (samples, samples < 2));
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            color_attachments: &[Some(RenderPassColorAttachment {
                view: &output,
                resolve_target: None,
                depth_slice: None,
                ops: Default::default(),
            })],
            depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                view: &depth,
                depth_ops: Some(Operations {
                    load: LoadOp::Load,
                    store: StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        tracer.resolve(&mut pass, &image);
        drop(pass);
        let read = d.create_buffer(&BufferDescriptor {
            label: None,
            size: 64 * 256,
            usage: BufferUsages::COPY_DST | BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        encoder.copy_texture_to_buffer(
            target.as_image_copy(),
            TexelCopyBufferInfo {
                buffer: &read,
                layout: TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(256),
                    rows_per_image: None,
                },
            },
            target.size(),
        );
        q.submit([encoder.finish()]);
        read.slice(..)
            .map_async(MapMode::Read, |r| assert!(r.is_ok()));
        d.poll(PollType::wait_indefinitely())?;
        let bytes = read.slice(..).get_mapped_range()?;
        let center = 32 * 256 + 32 * 4;
        assert!(
            bytes[center + 2] > 80 && bytes[center] == 0,
            "{:?}",
            &bytes[center..center + 4]
        );
        assert_eq!(&bytes[0..4], &[0, 0, 0, 255]);
    }
    Ok(())
}

#[test]
fn validate_shaders() -> Result<(), String> {
    let source = PATH_SHADER;
    let module = naga::front::wgsl::parse_str(source).map_err(|e| e.emit_to_string(source))?;
    naga::valid::Validator::new(
        naga::valid::ValidationFlags::all(),
        naga::valid::Capabilities::all(),
    )
    .validate(&module)
    .map_err(|e| e.emit_to_string(source))?;
    Ok(())
}
