import type { JointState, Pose, RobotConfig } from '@/types'

export class InverseKinematics {
  private config: RobotConfig

  constructor(config: RobotConfig) {
    this.config = config
  }

  forwardKinematics(jointStates: JointState[]): Pose {
    let x = 0, y = 0, z = 0
    let angle = 0

    for (let i = 0; i < jointStates.length; i++) {
      angle += jointStates[i].angle
      const length = this.config.linkLengths[i]
      x += length * Math.cos(angle)
      y += length * Math.sin(angle)
    }

    return { x, y, z: 0, rx: 0, ry: 0, rz: angle }
  }

  solveIK(target: Pose, initialGuess: JointState[]): JointState[] | null {
    const maxIterations = 100
    const tolerance = 0.01
    let joints = [...initialGuess]

    for (let iter = 0; iter < maxIterations; iter++) {
      const current = this.forwardKinematics(joints)
      const error = {
        x: target.x - current.x,
        y: target.y - current.y
      }

      if (Math.sqrt(error.x ** 2 + error.y ** 2) < tolerance) {
        return joints.map((j, i) => ({
          ...j,
          angle: this.clampAngle(joints[i].angle, i)
        }))
      }

      const jacobian = this.computeJacobian(joints)
      const deltaJoints = this.pseudoInverse(jacobian).map(row => 
        row[0] * error.x + row[1] * error.y
      )

      joints = joints.map((j, i) => ({
        ...j,
        angle: j.angle + deltaJoints[i] * 0.1
      }))
    }

    return null
  }

  private computeJacobian(joints: JointState[]): number[][] {
    const jacobian: number[][] = []
    let angle = 0
    const end = this.forwardKinematics(joints)

    for (let i = 0; i < joints.length; i++) {
      let x = 0, y = 0
      let a = 0
      for (let j = 0; j <= i; j++) {
        a += joints[j].angle
      }
      for (let j = i + 1; j < joints.length; j++) {
        a += joints[j].angle
        const len = this.config.linkLengths[j]
        x += len * Math.cos(a)
        y += len * Math.sin(a)
      }
      jacobian.push([-y, x])
    }

    return jacobian
  }

  private pseudoInverse(matrix: number[][]): number[][] {
    if (matrix.length === 2) {
      const [[a, b], [c, d]] = matrix
      const det = a * d - b * c
      if (Math.abs(det) < 1e-10) {
        return [[0, 0], [0, 0]]
      }
      return [
        [d / det, -b / det],
        [-c / det, a / det]
      ]
    }

    const transposed = matrix[0].map((_, i) => matrix.map(row => row[i]))
    const product = transposed[0].map((_, i) =>
      transposed.map(row => row[i] * matrix[i][0] + (row[1] || 0) * (matrix[i][1] || 0))
    )

    if (product.length === 2) {
      const [[a, b], [c, d]] = product
      const det = a * d - b * c
      if (Math.abs(det) < 1e-10) {
        return matrix.map(() => [0, 0])
      }
      const inv = [
        [d / det, -b / det],
        [-c / det, a / det]
      ]
      return matrix.map(row => [
        row[0] * inv[0][0] + (row[1] || 0) * inv[1][0],
        row[0] * inv[0][1] + (row[1] || 0) * inv[1][1]
      ])
    }

    return matrix.map((_, i) => matrix.map((_, j) => i === j ? 0.1 : 0))
  }

  private clampAngle(angle: number, jointIndex: number): number {
    const [min, max] = this.config.jointLimits[jointIndex]
    return Math.max(min, Math.min(max, angle))
  }

  computeTorques(jointStates: JointState[], velocity: number): JointState[] {
    return jointStates.map((joint, i) => {
      const mass = 1
      const length = this.config.linkLengths[i]
      const inertia = mass * length * length / 3
      const torque = inertia * joint.angularVelocity * velocity
      const [minT, maxT] = this.config.torqueLimits[i]
      return {
        ...joint,
        torque: Math.max(minT, Math.min(maxT, torque))
      }
    })
  }
}
