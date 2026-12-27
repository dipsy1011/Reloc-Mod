import CoreLocation
import Foundation

// MARK: - Joystick Progress & Thread-Safe Kinematic Driver

public struct JoystickProgress: Equatable, Sendable {
    public var currentLocation: TargetLocation
    public var traveledMeters: Double
    public var currentSpeedMps: Double
    public var headingDegrees: Double
    public var isMoving: Bool
    public var isCruiseLocked: Bool
    public var isWaitingForStartLock: Bool

    public init(
        currentLocation: TargetLocation,
        traveledMeters: Double = 0,
        currentSpeedMps: Double = 0,
        headingDegrees: Double = 0,
        isMoving: Bool = false,
        isCruiseLocked: Bool = false,
        isWaitingForStartLock: Bool = true
    ) {
        self.currentLocation = currentLocation
        self.traveledMeters = traveledMeters
        self.currentSpeedMps = currentSpeedMps
        self.headingDegrees = headingDegrees
        self.isMoving = isMoving
        self.isCruiseLocked = isCruiseLocked
        self.isWaitingForStartLock = isWaitingForStartLock
    }
}

/// Thread-safe manual 360° joystick kinematic driver evaluated directly on `AccessoryLocationSession`'s
/// background NMEA tick loop using monotonic time. Supports live thumb deflection as well as
/// background-safe heading cruise lock with zero main-thread timers.
public final class JoystickDriver: @unchecked Sendable {
    private let lock = NSLock()

    private var currentLat: Double
    private var currentLon: Double
    private var currentAlt: Double
    private var maxSpeedMps: Double
    private var realisticMotionEnabled: Bool

    private var stickMagnitude: Double = 0.0
    private var headingDegrees: Double = 0.0
    private var cruiseLocked: Bool = false
    private var isWaitingForStartLock: Bool

    private var currentSpeedMps: Double = 0.0
    private var traveledMeters: Double = 0.0
    private var lastAdvanceTime: TimeInterval?
    private var elapsedMovingTime: TimeInterval = 0.0
    private var altitudeNoiseMeters: Double = 0.0
    private var lastEmittedLocation: TargetLocation

    // MARK: Stochastic Pace Variation (realistic random speed changes)

    /// When enabled, the actual speed drifts smoothly and randomly around the slider value
    /// (bounded random walk + dual-harmonic breathing + occasional slow-down / speed-up episodes)
    /// instead of tracking it exactly.
    private var speedVariationEnabled: Bool
    private var paceRandomWalk: Double = 0.0
    private var paceEventOffset: Double = 0.0
    private var paceEventTarget: Double = 0.0
    private var paceEventRemaining: TimeInterval = 0.0
    private var nextPaceEventAt: TimeInterval = 0.0

    public init(
        initialLocation: TargetLocation,
        maxSpeedMps: Double,
        realisticMotionEnabled: Bool = true,
        speedVariationEnabled: Bool = true,
        waitForStartLock: Bool = true
    ) {
        self.currentLat = initialLocation.latitude
        self.currentLon = initialLocation.longitude
        self.currentAlt = initialLocation.altitude
        self.maxSpeedMps = max(0.3, min(50.0, maxSpeedMps))
        self.realisticMotionEnabled = realisticMotionEnabled
        self.speedVariationEnabled = speedVariationEnabled
        self.isWaitingForStartLock = waitForStartLock
        self.nextPaceEventAt = Double.random(in: 2.0...6.0)
        self.lastEmittedLocation = TargetLocation(
            latitude: initialLocation.latitude,
            longitude: initialLocation.longitude,
            altitude: initialLocation.altitude,
            speedKnots: 0.0,
            courseDegrees: 0.0
        )
    }

    public func currentTargetLocation() -> TargetLocation {
        lock.lock()
        defer { lock.unlock() }
        return lastEmittedLocation
    }

    public func initialProgress() -> JoystickProgress {
        lock.lock()
        defer { lock.unlock() }
        return makeProgressLocked(location: lastEmittedLocation)
    }

    public func isWaitingForLock() -> Bool {
        lock.lock()
        defer { lock.unlock() }
        return isWaitingForStartLock
    }

    public func isActivelyMoving() -> Bool {
        lock.lock()
        defer { lock.unlock() }
        return !isWaitingForStartLock && (cruiseLocked || stickMagnitude > 0.04 || currentSpeedMps > 0.05)
    }

    @discardableResult
    public func releaseStartLock(atMonotonicTime now: TimeInterval = ProcessInfo.processInfo.systemUptime) -> Bool {
        lock.lock()
        defer { lock.unlock() }
        if isWaitingForStartLock {
            isWaitingForStartLock = false
            lastAdvanceTime = now
            return true
        }
        return false
    }

    @discardableResult
    public func holdForRelock() -> Bool {
        lock.lock()
        defer { lock.unlock() }
        let changed = !isWaitingForStartLock
        isWaitingForStartLock = true
        currentSpeedMps = 0.0
        return changed
    }

    /// Updates thumb deflection (`0...1`) and true compass heading (`0..<360`, 0 = North, 90 = East).
    /// Returns `true` when transitioning from stationary to active motion so the session can nudge immediately.
    @discardableResult
    public func setInput(magnitude: Double, headingDegrees: Double?) -> Bool {
        lock.lock()
        defer { lock.unlock() }
        let wasIdle = !cruiseLocked && stickMagnitude <= 0.04
        let clampedMag = min(1.0, max(0.0, magnitude))
        stickMagnitude = clampedMag
        if let h = headingDegrees, h.isFinite {
            self.headingDegrees = ((h.truncatingRemainder(dividingBy: 360.0)) + 360.0).truncatingRemainder(dividingBy: 360.0)
        }
        let isNowActive = cruiseLocked || clampedMag > 0.04
        return wasIdle && isNowActive
    }

    public func setMaxSpeed(_ mps: Double) {
        lock.lock()
        maxSpeedMps = max(0.3, min(50.0, mps))
        lock.unlock()
    }

    public func setCruiseLocked(_ locked: Bool) {
        lock.lock()
        cruiseLocked = locked
        lock.unlock()
    }

    public func setRealisticMotionEnabled(_ enabled: Bool) {
        lock.lock()
        realisticMotionEnabled = enabled
        if !enabled {
            altitudeNoiseMeters = 0.0
        }
        lock.unlock()
    }

    /// Toggles stochastic pace variation (random, smoothly varying speed around the set speed).
    public func setSpeedVariationEnabled(_ enabled: Bool) {
        lock.lock()
        speedVariationEnabled = enabled
        if !enabled {
            paceRandomWalk = 0.0
            paceEventOffset = 0.0
            paceEventTarget = 0.0
            paceEventRemaining = 0.0
            nextPaceEventAt = 0.0
        } else if nextPaceEventAt <= 0.0 {
            nextPaceEventAt = elapsedMovingTime + Double.random(in: 2.0...6.0)
        }
        lock.unlock()
    }

    /// Updates the current terrain elevation asynchronously without altering lat/lon.
    public func updateAltitude(_ altitude: Double) {
        guard altitude.isFinite else { return }
        lock.lock()
        currentAlt = min(50_000.0, max(-500.0, altitude))
        lock.unlock()
    }

    public func advance(toMonotonicTime now: TimeInterval, stationaryJitter: Bool) -> (location: TargetLocation, progress: JoystickProgress) {
        lock.lock()
        defer { lock.unlock() }

        let dt: TimeInterval
        if let prev = lastAdvanceTime {
            dt = min(3.0, max(0.0, now - prev))
        } else {
            dt = 0.0
        }
        lastAdvanceTime = now

        if isWaitingForStartLock {
            currentSpeedMps = 0.0
            var loc = TargetLocation(
                latitude: currentLat,
                longitude: currentLon,
                altitude: currentAlt,
                speedKnots: 0.0,
                courseDegrees: 0.0
            )
            if stationaryJitter {
                loc = CoordinateTransform.applyMicroJitter(to: loc)
            }
            lastEmittedLocation = loc
            return (loc, makeProgressLocked(location: loc))
        }

        let effectiveMagnitude = cruiseLocked ? max(stickMagnitude, 1.0) : (stickMagnitude > 0.04 ? stickMagnitude : 0.0)
        var desiredSpeed = maxSpeedMps * effectiveMagnitude
        if desiredSpeed > 0.05 {
            if speedVariationEnabled {
                desiredSpeed = max(0.25, desiredSpeed * nextSpeedVariationFactorLocked(dt: dt))
            } else if realisticMotionEnabled {
                let wave = sin(elapsedMovingTime * 0.27) * 0.045
                desiredSpeed = max(0.25, desiredSpeed * (1.0 + wave))
            }
        } else if speedVariationEnabled {
            // Idle: let the drift decay so the next movement starts from a clean baseline.
            paceRandomWalk *= 0.85
            paceEventTarget = 0.0
            paceEventRemaining = 0.0
        }

        if dt > 0 {
            let accel = max(1.8, maxSpeedMps * 0.85)
            let decel = max(3.0, maxSpeedMps * 1.4)
            if desiredSpeed > currentSpeedMps {
                currentSpeedMps = min(desiredSpeed, currentSpeedMps + accel * dt)
            } else {
                currentSpeedMps = max(desiredSpeed, currentSpeedMps - decel * dt)
            }
        }

        if currentSpeedMps < 0.04 && effectiveMagnitude <= 0.04 {
            currentSpeedMps = 0.0
        }

        let stepMeters = currentSpeedMps * dt
        var emittedHeading = headingDegrees
        if stepMeters > 0.001 {
            elapsedMovingTime += dt
            var stepHeading = headingDegrees
            if realisticMotionEnabled {
                stepHeading = (stepHeading + Double.random(in: -1.8...1.8) + 360.0).truncatingRemainder(dividingBy: 360.0)
            }
            emittedHeading = stepHeading
            let moved = RouteGeometry.offset(
                latitude: currentLat,
                longitude: currentLon,
                meters: stepMeters,
                bearingDegrees: stepHeading
            )
            currentLat = moved.latitude
            currentLon = moved.longitude
            traveledMeters += stepMeters

            if realisticMotionEnabled {
                let altStep = Double.random(in: -0.08...0.08)
                altitudeNoiseMeters = max(-0.4, min(0.4, altitudeNoiseMeters * 0.85 + altStep))
            }
        }

        let isMoving = currentSpeedMps >= 0.05
        var loc = TargetLocation(
            latitude: currentLat,
            longitude: currentLon,
            altitude: min(50_000.0, max(-500.0, currentAlt + (isMoving && realisticMotionEnabled ? altitudeNoiseMeters : 0.0))),
            speedKnots: isMoving ? (currentSpeedMps * RouteGeometry.mpsToKnots) : 0.0,
            courseDegrees: isMoving ? emittedHeading : 0.0
        )
        if !isMoving && stationaryJitter {
            loc = CoordinateTransform.applyMicroJitter(to: loc)
        }
        lastEmittedLocation = loc
        return (loc, makeProgressLocked(location: loc))
    }

    // MARK: - Stochastic Speed Variation

    /// Returns a smooth, bounded multiplicative speed factor around `1.0`.
    ///
    /// Layered on top of the set speed so the simulated motion looks like a real walker / runner / driver:
    /// 1. a low-pass bounded random walk (slow, persistent pace drift),
    /// 2. a dual-harmonic "breathing" wave that never repeats exactly,
    /// 3. occasional pace episodes (brief slow-downs such as crossing a road, or short catch-up speed-ups).
    ///
    /// The final factor is clamped to `0.55...1.40`, so speed never collapses to zero and never runs away.
    private func nextSpeedVariationFactorLocked(dt: TimeInterval) -> Double {
        let step = min(2.0, max(0.0, dt))

        // 1) Low-pass bounded random walk: slow, persistent drift of the base pace.
        if step > 0 {
            let walkStep = Double.random(in: -0.11...0.11) * step
            let decay = exp(-step / 4.0)
            paceRandomWalk = max(-0.24, min(0.24, paceRandomWalk * decay + walkStep))
        }

        // 2) Dual-harmonic breathing wave (incommensurate frequencies so it never loops audibly).
        let harmonic = (sin(elapsedMovingTime * 0.47 + 0.6) * 0.55
            + sin(elapsedMovingTime * 0.163 + 2.1) * 0.45) * 0.065

        // 3) Occasional pace episodes: more often a brief slow-down, sometimes a short speed-up.
        if paceEventRemaining <= 0 {
            if nextPaceEventAt <= 0 {
                nextPaceEventAt = elapsedMovingTime + Double.random(in: 2.0...6.0)
            }
            if elapsedMovingTime >= nextPaceEventAt {
                let magnitude = Double.random(in: 0.10...0.26)
                if Double.random(in: 0...1) < 0.5 {
                    paceEventTarget = -magnitude
                    paceEventRemaining = Double.random(in: 2.0...6.0)
                } else {
                    paceEventTarget = magnitude
                    paceEventRemaining = Double.random(in: 1.5...4.0)
                }
            }
        } else if step > 0 {
            paceEventRemaining -= step
            if paceEventRemaining <= 0 {
                paceEventTarget = 0.0
                nextPaceEventAt = elapsedMovingTime + Double.random(in: 4.0...12.0)
            }
        }

        // Ease in / out of pace episodes (τ ≈ 0.6 s) so speed changes feel organically smooth.
        if step > 0 {
            let blend = 1.0 - exp(-step / 0.6)
            paceEventOffset += (paceEventTarget - paceEventOffset) * blend
        }

        let raw = 1.0 + harmonic + paceRandomWalk + paceEventOffset
        return max(0.55, min(1.40, raw))
    }

    private func makeProgressLocked(location: TargetLocation) -> JoystickProgress {
        JoystickProgress(
            currentLocation: location,
            traveledMeters: traveledMeters,
            currentSpeedMps: currentSpeedMps,
            headingDegrees: headingDegrees,
            isMoving: currentSpeedMps >= 0.05,
            isCruiseLocked: cruiseLocked,
            isWaitingForStartLock: isWaitingForStartLock
        )
    }
}
