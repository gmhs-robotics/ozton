#include "FieldVision.h"

kernel void fieldLuma(texture2d<half, access::read> camera [[texture(0)]],
                      texture2d<half, access::write> luma [[texture(1)]],
                      constant FrameParameters &frame [[buffer(0)]],
                      uint2 p [[thread_position_in_grid]]) {
    if (p.x >= luma.get_width() || p.y >= luma.get_height()) return;
    uint2 raw;
    switch (frame.counts.x) {
        case 1: // 90 deg CW (.right)
            raw = uint2(p.y, camera.get_height() - 1 - p.x);
            break;
        case 2: // 180 deg (.down)
            raw = uint2(camera.get_width() - 1 - p.x, camera.get_height() - 1 - p.y);
            break;
        case 3: // 270 deg CW (.left)
            raw = uint2(camera.get_width() - 1 - p.y, p.x);
            break;
        default: // 0 deg (.up)
            raw = p;
            break;
    }
    half4 sample = camera.read(raw);
    half value;
    if (frame.counts.y == 1) {
        // Native 420v luma uses studio-range levels 16…235.
        value = saturate((sample.r * 255.0h - 16.0h) / 219.0h);
    } else if (frame.counts.y == 2) {
        value = sample.r;
    } else {
        value = dot(sample.rgb, half3(0.2126h, 0.7152h, 0.0722h));
    }
    luma.write(half4(value), p);
}
