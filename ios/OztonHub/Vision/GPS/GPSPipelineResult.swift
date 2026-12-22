import CoreGraphics
import Foundation
import Metal
import simd

struct GPSPipelineResult: Sendable {
    let outlines: [FieldOutline]
    let pose: GpsPoseEstimate?
    let status: FieldAnalysis.Status
    let diagnosticReason: FieldAnalysis.DiagnosticReason
    let diagnostics: FieldDiagnosticsSnapshot?
    let gpuTime: TimeInterval
    let commandTime: TimeInterval

    static func read(
        field: GPSField,
        work: GPSWorkspace,
        intrinsics: CameraIntrinsics?,
        collectDiagnostics: Bool,
        gpuTime: TimeInterval,
        commandTime: TimeInterval
    ) -> GPSPipelineResult {
        let observations = work.selected.contents().bindMemory(to: MetalObservation.self, capacity: work.slotCount)
        let result = work.result.contents().load(as: MetalPose.self)
        let valid = (0..<work.slotCount).filter { observations[$0].identity.x == 1 }

        func outline(id: UInt32, image: [SIMD2<Float>]) -> FieldOutline {
            let points = image.map {
                CGPoint(
                    x: (Double($0.x) + 0.5) / Double(work.width),
                    y: (Double($0.y) + 0.5) / Double(work.height)
                )
            }
            return FieldOutline(kind: .gps, id: id, corners: points)
        }

        func makeOutline(_ i: Int) -> FieldOutline {
            let obs = observations[i]
            return outline(id: obs.identity.z, image: [obs.image.0, obs.image.1, obs.image.2, obs.image.3])
        }

        func buildDiagnostics(
            localized: Bool,
            mask: UInt64,
            fallbackReason: String?,
            verifiedStrips: [MetalVerifiedStrip] = [],
            junctionInliers: [GPSJunctionDiagnostic] = []
        ) -> FieldDiagnosticsSnapshot? {
            guard collectDiagnostics else { return nil }
            let counters = work.counters.contents().bindMemory(to: UInt32.self, capacity: 4)
            var slots: [StripSlotDiagnostic] = []
            for i in 0..<work.slotCount {
                let obs = observations[i]
                guard obs.identity.x == 1 else { continue }
                let accepted = localized && ((mask & (1 << i)) != 0)
                let reason: String? = accepted
                    ? nil
                    : (localized ? "excluded_outlier_from_pose_fit" : fallbackReason)
                slots.append(StripSlotDiagnostic(
                    slot: i,
                    stripID: obs.identity.z,
                    column: Int(obs.world.0.w.rounded()),
                    bits: Int(obs.world.1.w.rounded()),
                    quality: obs.identity.w,
                    acceptedInlier: accepted,
                    rejectionReason: reason,
                    reprojectionRMSEPx: localized ? intrinsics.flatMap {
                        Self.reprojectionError(obs, pose: result, intrinsics: $0)
                    } : nil
                ))
            }
            return FieldDiagnosticsSnapshot(
                activeTiles: counters[0],
                activeTileCap: UInt32(GPSWorkspace.maxActiveGPSTiles),
                rawObservations: counters[1],
                observationCap: UInt32(GPSWorkspace.maxGPSObservations),
                ambiguousCount: counters[2],
                geometryRejectedCount: counters[3],
                poseStatusCode: result.details.x,
                gpsSlots: slots,
                gpsJunctionInliers: junctionInliers,
                verifiedGPSOutlines: verifiedStrips.map {
                    VerifiedGPSOutlineDiagnostic(stripID: $0.span.x, column: $0.span.y, bits: $0.span.z)
                }
            )
        }

        guard result.details.x == 1, let intrinsics else {
            let outlines = valid.map(makeOutline)
            let counters = work.counters.contents().bindMemory(to: UInt32.self, capacity: 4)
            let sawAmbiguous = counters[2] > 0
            let hasGPSOutline = !outlines.isEmpty
            let status: FieldAnalysis.Status
            let reason: FieldAnalysis.DiagnosticReason
            if intrinsics == nil {
                status = .noCalibration
                reason = .missingIntrinsics
            } else if result.details.x == 3 || (!hasGPSOutline && sawAmbiguous) {
                status = .ambiguous
                reason = .ambiguous
            } else {
                status = .noSupport
                if result.details.x == 5 {
                    reason = .residualRejected
                } else if hasGPSOutline || counters[3] > 0 {
                    reason = .geometryRejected
                } else {
                    reason = .noDecode
                }
            }
            return GPSPipelineResult(
                outlines: outlines,
                pose: nil,
                status: status,
                diagnosticReason: reason,
                diagnostics: buildDiagnostics(localized: false, mask: 0, fallbackReason: reason.rawValue),
                gpuTime: gpuTime,
                commandTime: commandTime
            )
        }

        let mask = UInt64(result.details.z) | (UInt64(result.details.w) << 32)
        let verified = work.verifiedStrips.contents().bindMemory(to: MetalVerifiedStrip.self, capacity: work.slotCount)
        let verifiedStrips = UnsafeBufferPointer(start: verified, count: work.slotCount).filter { $0.span.x != 0 }
        let fittedOutlines = valid.compactMap { i -> FieldOutline? in
            let obs = observations[i]
            guard (mask & (1 << i)) != 0 else { return nil }
            let begin = UInt32(obs.world.0.w)
            let end = begin + UInt32(obs.world.1.w)
            // Preserve a disjoint decoded span when projection cannot verify it.
            if verifiedStrips.contains(where: {
                $0.span.x == obs.identity.z && $0.span.y < end && begin < $0.span.y + $0.span.z
            }) { return nil }
            return makeOutline(i)
        }
        let verifiedOutlines = verifiedStrips.map { strip in
            outline(id: strip.span.x, image: [strip.image.0, strip.image.1, strip.image.2, strip.image.3])
        }
        let junctionInliers = field.strips.enumerated().compactMap { index, strip -> GPSJunctionDiagnostic? in
            let points = result.junctionCounts[index]
            return points > 0 ? GPSJunctionDiagnostic(stripID: strip.id, points: points) : nil
        }
        let fittedStrips = valid.filter { mask & (1 << $0) != 0 }.map { Int(observations[$0].identity.z) }
        let strips = Set(fittedStrips + junctionInliers.map { Int($0.stripID) }).sorted()
        let pose = GpsPoseEstimate(
            xM: Double(result.center.x), yM: Double(result.center.y), zM: Double(result.center.z),
            headingRad: Double(result.center.w), reprojectionRMSEPx: Double(result.forward.w),
            inlierRatio: Double(result.up.w), pointCount: Int(result.details.y), stripIDs: strips,
            intrinsicsSource: intrinsics.source,
            forwardVector: SIMD3(Double(result.forward.x), Double(result.forward.y), Double(result.forward.z)),
            upVector: SIMD3(Double(result.up.x), Double(result.up.y), Double(result.up.z)),
            intrinsics: intrinsics,
            fieldMap: field.identity
        )
        return GPSPipelineResult(
            outlines: fittedOutlines + verifiedOutlines,
            pose: pose,
            status: .localized,
            diagnosticReason: .none,
            diagnostics: buildDiagnostics(
                localized: true, mask: mask, fallbackReason: nil, verifiedStrips: verifiedStrips,
                junctionInliers: junctionInliers
            ),
            gpuTime: gpuTime,
            commandTime: commandTime
        )
    }

    private static func reprojectionError(
        _ observation: MetalObservation, pose: MetalPose, intrinsics: CameraIntrinsics
    ) -> Float? {
        func xyz(_ p: SIMD4<Float>) -> SIMD3<Float> { SIMD3(p.x, p.y, p.z) }
        let forward = xyz(pose.forward)
        let up = xyz(pose.up)
        let worldToCamera = simd_transpose(simd_float3x3(simd_cross(forward, up), -up, forward))
        let eye = xyz(pose.center)
        let focal = SIMD2(Float(intrinsics.fx), Float(intrinsics.fy))
        let center = SIMD2(Float(intrinsics.cx), Float(intrinsics.cy))
        let points = [observation.world.0, observation.world.1, observation.world.2, observation.world.3]
        let pixels = [observation.image.0, observation.image.1, observation.image.2, observation.image.3]
        var squaredError: Float = 0
        for (world, pixel) in zip(points, pixels) {
            let p = worldToCamera * (xyz(world) - eye)
            guard p.z > 0 else { return nil }
            let reprojection = focal * SIMD2(p.x, p.y) / p.z + center
            squaredError += simd_length_squared(reprojection - pixel)
        }
        return squaredError.isFinite ? sqrt(squaredError / 4) : nil
    }
}
