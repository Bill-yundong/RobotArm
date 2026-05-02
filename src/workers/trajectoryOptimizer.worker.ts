import type {
  JointState,
  Pose,
  Trajectory,
  OptimizationObjective,
  OptimizationResult,
  RobotConfig
} from '@/types'

interface OptimizeRequest {
  type: 'optimize'
  initialTrajectory: Trajectory
  objectives: OptimizationObjective[]
  config: RobotConfig
}

interface ProgressMessage {
  type: 'progress'
  iteration: number
  objectives: { [key: string]: number }
}

interface ResultMessage {
  type: 'result'
  result: OptimizationResult
}

type WorkerMessage = ProgressMessage | ResultMessage

function forwardKinematics(jointStates: JointState[], config: RobotConfig): Pose {
  let x = 0, y = 0, z = 0
  let angle = 0

  for (let i = 0; i < jointStates.length; i++) {
    angle += jointStates[i].angle
    const length = config.linkLengths[i]
    x += length * Math.cos(angle)
    y += length * Math.sin(angle)
  }

  return { x, y, z: 0, rx: 0, ry: 0, rz: angle }
}

function computeDistanceObjective(trajectory: Trajectory): number {
  let total = 0
  for (let i = 1; i < trajectory.points.length; i++) {
    const dx = trajectory.points[i].pose.x - trajectory.points[i-1].pose.x
    const dy = trajectory.points[i].pose.y - trajectory.points[i-1].pose.y
    total += Math.sqrt(dx * dx + dy * dy)
  }
  return total
}

function computeEnergyObjective(trajectory: Trajectory): number {
  return trajectory.points.reduce((sum, p) => sum + p.kineticEnergy, 0)
}

function computeSmoothnessObjective(trajectory: Trajectory): number {
  let total = 0
  for (let i = 1; i < trajectory.points.length; i++) {
    for (let j = 0; j < trajectory.points[i].jointStates.length; j++) {
      const delta = Math.abs(
        trajectory.points[i].jointStates[j].angle -
        trajectory.points[i-1].jointStates[j].angle
      )
      total += delta * delta
    }
  }
  return total
}

function evaluateObjectives(
  trajectory: Trajectory,
  objectives: OptimizationObjective[]
): { [key: string]: number } {
  const values: { [key: string]: number } = {}
  for (const obj of objectives) {
    switch (obj.type) {
      case 'distance':
        values[obj.type] = computeDistanceObjective(trajectory)
        break
      case 'energy':
        values[obj.type] = computeEnergyObjective(trajectory)
        break
      case 'smoothness':
        values[obj.type] = computeSmoothnessObjective(trajectory)
        break
    }
  }
  return values
}

function computeWeightedSum(
  values: { [key: string]: number },
  objectives: OptimizationObjective[]
): number {
  let sum = 0
  for (const obj of objectives) {
    sum += (values[obj.type] || 0) * obj.weight
  }
  return sum
}

function perturbTrajectory(trajectory: Trajectory, scale: number = 0.1): Trajectory {
  return {
    ...trajectory,
    points: trajectory.points.map(point => ({
      ...point,
      jointStates: point.jointStates.map(js => ({
        ...js,
        angle: js.angle + (Math.random() - 0.5) * scale,
        angularVelocity: js.angularVelocity + (Math.random() - 0.5) * scale * 0.5
      }))
    }))
  }
}

function optimizeTrajectory(
  initialTrajectory: Trajectory,
  objectives: OptimizationObjective[],
  config: RobotConfig
): OptimizationResult {
  let current = { ...initialTrajectory }
  let best = { ...initialTrajectory }
  let currentValues = evaluateObjectives(current, objectives)
  let bestValues = { ...currentValues }
  let bestScore = computeWeightedSum(bestValues, objectives)

  const maxIterations = 200
  let iterations = 0
  let temperature = 1.0
  const coolingRate = 0.97

  // 立即发送初始进度
  self.postMessage({
    type: 'progress',
    iteration: 0,
    objectives: currentValues
  } as ProgressMessage)

  while (iterations < maxIterations && temperature > 0.01) {
    iterations++
    
    const candidate = perturbTrajectory(current, temperature)
    const candidateValues = evaluateObjectives(candidate, objectives)
    const candidateScore = computeWeightedSum(candidateValues, objectives)

    if (candidateScore < bestScore) {
      best = candidate
      bestValues = candidateValues
      bestScore = candidateScore
    }

    const delta = candidateScore - computeWeightedSum(currentValues, objectives)
    if (delta < 0 || Math.random() < Math.exp(-delta / temperature)) {
      current = candidate
      currentValues = candidateValues
    }

    temperature *= coolingRate

    // 更频繁地发送进度消息
    if (iterations % 10 === 0) {
      self.postMessage({
        type: 'progress',
        iteration: iterations,
        objectives: currentValues
      } as ProgressMessage)
    }
  }

  return {
    trajectory: best,
    objectives: bestValues,
    convergence: iterations < maxIterations,
    iterations
  }
}

self.onmessage = (e: MessageEvent<OptimizeRequest>) => {
  if (e.data.type === 'optimize') {
    const result = optimizeTrajectory(
      e.data.initialTrajectory,
      e.data.objectives,
      e.data.config
    )
    self.postMessage({ type: 'result', result } as ResultMessage)
  }
}
