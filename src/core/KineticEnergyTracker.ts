import type { JointState, Pose, TrajectoryPoint, RobotConfig } from '@/types'

export class KineticEnergyTracker {
  private config: RobotConfig
  private history: TrajectoryPoint[] = []
  private lastPose: Pose | null = null
  private lastTime: number = 0

  constructor(config: RobotConfig) {
    this.config = config
  }

  addPoint(timestamp: number, pose: Pose, jointStates: JointState[]): TrajectoryPoint {
    let kineticEnergy = 0

    if (this.lastPose && this.lastTime > 0) {
      const dt = (timestamp - this.lastTime) / 1000
      if (dt > 0) {
        const dx = (pose.x - this.lastPose.x) / dt
        const dy = (pose.y - this.lastPose.y) / dt
        const dz = (pose.z - this.lastPose.z) / dt
        const linearKE = 0.5 * (dx * dx + dy * dy + dz * dz)

        let rotationalKE = 0
        for (let i = 0; i < jointStates.length; i++) {
          const mass = 1
          const length = this.config.linkLengths[i]
          const inertia = mass * length * length / 3
          rotationalKE += 0.5 * inertia * jointStates[i].angularVelocity * jointStates[i].angularVelocity
        }

        kineticEnergy = linearKE + rotationalKE
      }
    }

    const point: TrajectoryPoint = {
      timestamp,
      pose,
      jointStates,
      kineticEnergy
    }

    this.history.push(point)
    this.lastPose = pose
    this.lastTime = timestamp

    return point
  }

  getPathEnergyProfile(): { x: number, y: number, energy: number }[] {
    return this.history.map(p => ({
      x: p.pose.x,
      y: p.pose.y,
      energy: p.kineticEnergy
    }))
  }

  getTotalEnergy(): number {
    return this.history.reduce((sum, p) => sum + p.kineticEnergy, 0)
  }

  getPeakEnergy(): number {
    return this.history.length > 0 
      ? Math.max(...this.history.map(p => p.kineticEnergy))
      : 0
  }

  getAverageEnergy(): number {
    return this.history.length > 0
      ? this.getTotalEnergy() / this.history.length
      : 0
  }

  clear() {
    this.history = []
    this.lastPose = null
    this.lastTime = 0
  }

  getHistory(): TrajectoryPoint[] {
    return [...this.history]
  }
}
