// Layout mirrors constraints.rs. Each color is a matching of the dynamic
// bodies, so all blocks in that color have exclusive write access.
struct Body {
    linear: vec4f,
    angular: vec4f,
    inv_mass: vec4f,
}
struct Row {
    axis: vec4f,       // .w = target speed
    angular_a: vec4f,  // .w = lower impulse bound
    angular_b: vec4f,  // .w = upper impulse bound
    response_a: vec4f, // .w = scalar effective mass
    response_b: vec4f, // .w = coefficient of friction
}

@group(0) @binding(0) var<storage, read_write> bodies: array<Body>;
@group(0) @binding(1) var<storage, read> rows: array<Row>;
@group(0) @binding(2) var<storage, read> blocks: array<vec4u>;
@group(0) @binding(3) var<storage, read> colors: array<vec2u>;
@group(0) @binding(4) var<storage, read_write> impulses: array<f32>;
@group(0) @binding(5) var<uniform> params: vec4u;

fn trial(i: u32, a: Body, b: Body) -> f32 {
    let row = rows[i];
    let speed = dot(row.axis.xyz, b.linear.xyz - a.linear.xyz)
        + dot(row.angular_b.xyz, b.angular.xyz) - dot(row.angular_a.xyz, a.angular.xyz);
    return impulses[i] + (row.axis.w - speed) * row.response_a.w;
}

fn apply_impulse(i: u32, total: f32, a: ptr<function, Body>, b: ptr<function, Body>) {
    let diff = total - impulses[i];
    impulses[i] = total;
    let row = rows[i];
    let impulse = vec4f(row.axis.xyz * diff, 0.);
    (*a).linear -= (*a).inv_mass * impulse;
    (*b).linear += (*b).inv_mass * impulse;
    (*a).angular -= vec4f(row.response_a.xyz * diff, 0.);
    (*b).angular += vec4f(row.response_b.xyz * diff, 0.);
}

fn solve_block(block: vec4u) {
    var a = bodies[block.x];
    var b = bodies[block.y];
    for (var i = block.z; i < block.w; i++) {
        let row = rows[i];
        let total = clamp(trial(i, a, b), row.angular_a.w, row.angular_b.w);
        apply_impulse(i, total, &a, &b);
        // Frictional normals own the next two rows. Project the tangential
        // impulse onto the Coulomb disk after updating the normal.
        if row.response_b.w > 0. {
            let limit = row.response_b.w * total;
            var tangent = vec2f(trial(i+1u, a, b), trial(i+2u, a, b));
            let magnitude = length(tangent);
            if magnitude > limit {
                tangent *= limit / magnitude;
            }
            apply_impulse(i+1u, tangent.x, &a, &b);
            apply_impulse(i+2u, tangent.y, &a, &b);
            i += 2u;
        }
    }
    if block.x != 0u { bodies[block.x] = a; }
    if block.y != 0u { bodies[block.y] = b; }
}

// A world must fit in one synchronization domain. Stride over wide colors.
@compute @workgroup_size(64)
fn solve(@builtin(local_invocation_index) lane: u32) {
    for (var iteration = 0u; iteration < params.x; iteration++) {
        for (var color = 0u; color < params.y; color++) {
            let span = colors[color];
            for (var i = span.x + lane; i < span.y; i += 64u) {
                solve_block(blocks[i]);
            }
            storageBarrier();
        }
    }
}
