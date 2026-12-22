import CoreGraphics
import CoreVideo
import simd
@testable import OztonHub

extension MetalFieldVisionTestCase {
    /// Renders exact 3D VEX GPS strips from shared production `GPSField` geometry into a
    /// `CVPixelBuffer`, for deterministic multi-wall, opposing-wall, occlusion, illumination
    /// ramp/shadow, glare, and 1080p-vs-4K resolution tests.
    func renderSyntheticGPSField(
        field: GPSField = .portable,
        width: Int,
        height: Int,
        intrinsics k: CameraIntrinsics,
        eye: SIMD3<Double>,
        lookAt: SIMD3<Double>,
        visibleStripIDs: Set<UInt32> = [1, 2, 3, 4],
        occludeColumnRanges: [UInt32: ClosedRange<Int>] = [:],
        erasedColumns: [UInt32: Set<Int>] = [:],
        clippedColumns: [UInt32: Set<Int>] = [:],
        extendOuterEdgesFor: Set<UInt32> = [],
        stripLevels: ((UInt32, Int) -> (black: Double, white: Double))? = nil,
        noiseAmplitude: Double = 0.0
    ) throws -> CVPixelBuffer {
        let buffer = try allocateFrame(width: width, height: height)
        let fwd = simd_normalize(lookAt - eye)
        let worldUp = SIMD3<Double>(0, 0, 1)
        let right = simd_normalize(simd_cross(fwd, worldUp))
        let up = simd_normalize(simd_cross(right, fwd))

        func project(_ w: SIMD3<Double>) -> CGPoint? {
            let d = w - eye
            let cx = simd_dot(d, right)
            let cy = -simd_dot(d, up)
            let cz = simd_dot(d, fwd)
            guard cz > 0.15 else { return nil }
            let u = k.fx * (cx / cz) + k.cx
            let v = k.fy * (cy / cz) + k.cy
            return CGPoint(x: u, y: Double(height) - v)
        }

        try draw(buffer) { ctx in
            // Neutral mid-gray background (wall/floor)
            ctx.setFillColor(gray: 0.78, alpha: 1.0)
            ctx.fill(CGRect(x: 0, y: 0, width: width, height: height))

            let colWidth = Double(field.columnWidth)
            let rowHeight = Double(field.rowHeightM)
            let pattern = field.pattern
            let cols = field.columnsPerStrip

            for strip in field.strips where visibleStripIDs.contains(strip.id) {
                let origin = SIMD3<Double>(
                    Double(strip.startTopCornerM.x),
                    Double(strip.startTopCornerM.y),
                    Double(strip.startTopCornerM.z)
                )
                let tangent = SIMD3<Double>(
                    Double(strip.columnTangent.x),
                    Double(strip.columnTangent.y),
                    Double(strip.columnTangent.z)
                )
                let down = SIMD3<Double>(0, 0, -rowHeight)
                let inward = simd_normalize(simd_cross(down, tangent))
                // Skip back-facing walls
                let stripMid = origin + tangent * (0.5 * Double(cols) * colWidth) + down
                if simd_dot(inward, eye - stripMid) <= 0.05 { continue }

                // White backing band behind the strip
                if let b0 = project(origin - down * 0.45),
                   let b1 = project(origin + tangent * (Double(cols) * colWidth) - down * 0.45),
                   let b2 = project(origin + tangent * (Double(cols) * colWidth) + down * 2.45),
                   let b3 = project(origin + down * 2.45) {
                    ctx.setFillColor(gray: 0.94, alpha: 1.0)
                    ctx.beginPath()
                    ctx.move(to: b0)
                    ctx.addLine(to: b1)
                    ctx.addLine(to: b2)
                    ctx.addLine(to: b3)
                    ctx.closePath()
                    ctx.fillPath()
                }

                let occluded = occludeColumnRanges[strip.id]
                for c in 0..<cols {
                    if occluded?.contains(c) == true || erasedColumns[strip.id]?.contains(c) == true { continue }
                    let isClipped = clippedColumns[strip.id]?.contains(c) == true
                    let levels = stripLevels?(strip.id, c) ?? (black: 0.06, white: 0.94)
                    let bit = pattern[(strip.phase + c) % pattern.count] == 1
                    let x0 = origin + tangent * (Double(c) * colWidth)
                    let x1 = origin + tangent * (Double(c + 1) * colWidth)
                    for row in 0..<2 {
                        let isBlack = (row == 0) ? bit : !bit
                        let extensionRows = extendOuterEdgesFor.contains(strip.id) ? 3.0 : 0.0
                        let z0 = down * (Double(row) - (row == 0 ? extensionRows : 0))
                        let z1 = down * (Double(row + 1) + (row == 1 ? extensionRows : 0))
                        guard let p0 = project(x0 + z0),
                              let p1 = project(x1 + z0),
                              let p2 = project(x1 + z1),
                              let p3 = project(x0 + z1) else { continue }
                        let gray = isClipped ? 0.99 : (isBlack ? levels.black : levels.white)
                        ctx.setFillColor(gray: gray, alpha: 1.0)
                        ctx.beginPath()
                        ctx.move(to: p0)
                        ctx.addLine(to: p1)
                        ctx.addLine(to: p2)
                        ctx.addLine(to: p3)
                        ctx.closePath()
                        ctx.fillPath()
                    }
                }
            }
        }

        if noiseAmplitude > 0 {
            CVPixelBufferLockBaseAddress(buffer, [])
            defer { CVPixelBufferUnlockBaseAddress(buffer, []) }
            if let base = CVPixelBufferGetBaseAddress(buffer)?.assumingMemoryBound(to: UInt8.self) {
                let bytesPerRow = CVPixelBufferGetBytesPerRow(buffer)
                var rng: UInt64 = 0x5EED_C0DE_1234_5678
                for y in 0..<height {
                    let rowPtr = base + y * bytesPerRow
                    for x in 0..<width {
                        rng = rng &* 6364136223846793005 &+ 1442695040888963407
                        let n = (Double(Int64(bitPattern: rng) >> 40) / Double(1 << 23)) * noiseAmplitude * 255.0
                        let idx = x * 4
                        for ch in 0..<3 {
                            let val = Double(rowPtr[idx + ch]) + n
                            rowPtr[idx + ch] = UInt8(max(0, min(255, val)))
                        }
                    }
                }
            }
        }

        return buffer
    }
}
