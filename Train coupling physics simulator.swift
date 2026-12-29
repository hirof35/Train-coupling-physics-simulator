import Foundation

struct TrackEnvironment {
    var slopeRadians: Double = 0      // +で上り勾配
    var gravity: Double = 9.8
    var stopLinePosition: Double = 120
}

struct CarState: Identifiable {
    let id: String
    let mass: Double
    let length: Double
    var position: Double
    var velocity: Double
    var brakeMax: Double
    var brakeRatio: Double = 0
    var coupledToNext: Bool = false
}

final class SlopeTrainEngine {
    var env: TrackEnvironment
    var restGap: Double = 1.2
    var springK: Double = 180
    var damping: Double = 18
    var latchMaxRelativeSpeed: Double = 3.5
    private(set) var cars: [CarState]

    init(cars: [CarState], env: TrackEnvironment = TrackEnvironment()) {
        self.cars = cars
        self.env = env
    }

    @discardableResult
    func step(dt: Double, subSteps: Int = 8) -> (overrun: Bool, newlyCoupled: Int) {
        guard !cars.isEmpty, subSteps > 0 else { return (false, 0) }
        let h = dt / Double(subSteps)
        let gradeAccel = -env.gravity * sin(env.slopeRadians)
        var newlyCoupled = 0

        for _ in 0..<subSteps {
            var forces = Array(repeating: 0.0, count: cars.count)

            for i in cars.indices {
                forces[i] += cars[i].mass * gradeAccel
                forces[i] -= cars[i].velocity * 0.15 * cars[i].mass
            }

            if cars.count >= 2 {
                for i in 0..<(cars.count - 1) {
                    let gap = (cars[i + 1].position - cars[i].position) - cars[i].length
                    let relV = cars[i + 1].velocity - cars[i].velocity
                    if cars[i].coupledToNext {
                        let f = springK * (gap - restGap) + damping * relV
                        forces[i] += f
                        forces[i + 1] -= f
                    } else if gap <= 0 {
                        let f = max(0, springK * 2.5 * (-gap) - damping * 1.5 * relV)
                        forces[i] -= f
                        forces[i + 1] += f
                        if abs(relV) <= latchMaxRelativeSpeed {
                            cars[i].coupledToNext = true
                            newlyCoupled += 1
                        }
                    }
                }
            }

            for i in cars.indices {
                let brakeForce = cars[i].brakeMax * cars[i].brakeRatio
                if abs(cars[i].velocity) > 0.05 {
                    let dir = cars[i].velocity > 0 ? 1.0 : -1.0
                    forces[i] -= dir * brakeForce
                } else if abs(forces[i]) <= brakeForce {
                    cars[i].velocity = 0
                    forces[i] = 0
                }
                cars[i].velocity += (forces[i] / cars[i].mass) * h
                cars[i].position += cars[i].velocity * h
            }
        }

        let overrun = (cars[0].position + cars[0].length) > env.stopLinePosition
        return (overrun, newlyCoupled)
    }
}
