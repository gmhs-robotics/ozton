import Metal

/// Mirrors `StripLandmark` in `GPS/GPSVision.h`.
struct MetalStrip {
    var origin, column, down: SIMD4<Float>
    var identity: SIMD4<UInt32>
}

/// Mirrors `ActiveGPSTile` in `GPS/GPSVision.h`.
struct MetalActiveGPSTile {
    var origin: SIMD2<Float>
    var tangent: SIMD2<Float>
}

/// Mirrors `PoseResult` in `GPS/GPSVision.h`.
struct MetalPose {
    var center, forward, up: SIMD4<Float>
    var details: SIMD4<UInt32>
    var junctionCounts: SIMD4<UInt32>
}

/// Mirrors `VerifiedStrip` in `GPS/GPSVision.h`.
struct MetalVerifiedStrip {
    var image: (SIMD2<Float>, SIMD2<Float>, SIMD2<Float>, SIMD2<Float>)
    var span: SIMD4<UInt32>
}

/// Mirrors `GPSJunction` in `GPS/GPSVision.h`.
struct MetalGPSJunction {
    var world: SIMD4<Float>
    var image: SIMD2<Float>
}

final class GPSWorkspace {
    static let maxActiveGPSTiles = 16384
    static let maxGPSObservations = 8192
    static let gpsSlotsPerStrip = 2

    static func poseHypothesisCount(gpsSlots: Int) -> Int { 2 * gpsSlots * gpsSlots }

    let width, height, slotCount: Int
    let coarseGrid: MTLSize
    let counters: any MTLBuffer
    let activeTiles: any MTLBuffer
    let gpsObservations: any MTLBuffer
    let selected: any MTLBuffer
    let hypotheses: any MTLBuffer
    let result: any MTLBuffer
    let verifiedStrips: any MTLBuffer
    let gpsJunctions: any MTLBuffer
    let gpsJunctionCounts: any MTLBuffer

    init(device: any MTLDevice, width: Int, height: Int, stripCount: Int, columnsPerStrip: Int) throws {
        self.width = width
        self.height = height
        slotCount = stripCount * Self.gpsSlotsPerStrip
        coarseGrid = MTLSize(width: (width + 15) / 16, height: (height + 7) / 8, depth: 1)

        guard let counters = device.makeBuffer(length: MemoryLayout<UInt32>.stride * 4, options: .storageModeShared),
              let activeTiles = device.makeBuffer(
                  length: Self.maxActiveGPSTiles * MemoryLayout<MetalActiveGPSTile>.stride,
                  options: .storageModePrivate
              ),
              let gpsObservations = device.makeBuffer(
                  length: Self.maxGPSObservations * MemoryLayout<MetalObservation>.stride,
                  options: .storageModePrivate
              ),
              let selected = device.makeBuffer(
                  length: slotCount * MemoryLayout<MetalObservation>.stride,
                  options: .storageModeShared
              ),
              let hypotheses = device.makeBuffer(
                  length: Self.poseHypothesisCount(gpsSlots: slotCount) * MemoryLayout<MetalPose>.stride,
                  options: .storageModePrivate
              ),
              let result = device.makeBuffer(
                  length: MemoryLayout<MetalPose>.stride,
                  options: .storageModeShared
              ),
              let verifiedStrips = device.makeBuffer(
                  length: slotCount * MemoryLayout<MetalVerifiedStrip>.stride,
                  options: .storageModeShared
              ),
              let gpsJunctions = device.makeBuffer(
                  length: stripCount * columnsPerStrip * MemoryLayout<MetalGPSJunction>.stride,
                  options: .storageModePrivate
              ),
              let gpsJunctionCounts = device.makeBuffer(
                  length: stripCount * MemoryLayout<UInt32>.stride,
                  options: .storageModePrivate
              )
        else { throw MetalVisionContext.Failure.resource }

        self.counters = counters
        self.activeTiles = activeTiles
        self.gpsObservations = gpsObservations
        self.selected = selected
        self.hypotheses = hypotheses
        self.result = result
        self.verifiedStrips = verifiedStrips
        self.gpsJunctions = gpsJunctions
        self.gpsJunctionCounts = gpsJunctionCounts
    }
}
