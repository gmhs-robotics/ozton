#include "FieldVision.h"

kernel void fieldLuma(texture2d<half, access::read> camera [[texture(0)]],
                      texture2d<half, access::write> luma [[texture(1)]],
                      constant FrameParameters &frame [[buffer(0)]],
                      uint2 p [[thread_position_in_grid]]) {
    if (p.x >= luma.get_width() || p.y >= luma.get_height()) return;
    uint2 raw = frame.counts.x == 1 ? uint2(p.y, camera.get_height() - 1 - p.x) : p;
    half value = dot(camera.read(raw).rgb, half3(0.2126h, 0.7152h, 0.0722h));
    luma.write(half4(value), p);
}
