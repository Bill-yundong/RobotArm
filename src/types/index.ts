export interface JointState {
  angle: number
  torque: number
  angularVelocity: number
}

export interface RobotConfig {
  jointCount: number
  linkLengths: number[]
  jointLimits: [number, number][]
  torqueLimits: [number, number][]
}

export interface Pose {
  x: number
  y: number
  z: number
  rx: number
  ry: number
  rz: number
}

export interface TrajectoryPoint {
  timestamp: number
  pose: Pose
  jointStates: JointState[]
  kineticEnergy: number
}

export interface Trajectory {
  id: string
  name: string
  version: number
  createdAt: number
  updatedAt: number
  points: TrajectoryPoint[]
}

export interface OptimizationObjective {
  type: 'distance' | 'energy' | 'smoothness'
  weight: number
}

export interface OptimizationResult {
  trajectory: Trajectory
  objectives: { [key: string]: number }
  convergence: boolean
  iterations: number
}
