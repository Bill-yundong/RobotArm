<template>
  <div class="app">
    <header class="header">
      <h1>协作机器人逆运动学预演系统</h1>
      <div class="header-stats">
        <span v-if="totalEnergy !== null">总动能: {{ totalEnergy.toFixed(2) }} J</span>
        <span v-if="peakEnergy !== null">峰值动能: {{ peakEnergy.toFixed(2) }} J</span>
      </div>
    </header>
    
    <main class="main">
      <div class="viewer-panel">
        <canvas ref="canvasRef" class="canvas"></canvas>
        <div class="control-panel">
          <div class="control-header">
            <div class="trajectory-status">
              <span v-if="isTeaching" class="teaching-indicator">
                正在示教...
                <span class="point-count">({{ trajectory.points.length }}/{{ MAX_TEACHING_POINTS }})</span>
              </span>
              <span v-else-if="trajectory.points.length > 0" class="trajectory-info">
                当前轨迹: {{ trajectory.points.length }} 个点
              </span>
            </div>
          </div>
          <div class="joint-controls">
            <div v-for="(joint, i) in jointStates" :key="i" class="joint-control">
              <label>关节 {{ i + 1 }}:</label>
              <input type="range" v-model.number="jointStates[i].angle"
                :min="robotConfig.jointLimits[i][0]" :max="robotConfig.jointLimits[i][1]"
                step="0.01" @input="updateRobot">
              <span>{{ (jointStates[i].angle * 180 / Math.PI).toFixed(1) }}°</span>
              <span class="torque" :style="{ color: getTorqueColor(joint.torque, i) }">
                T: {{ joint.torque.toFixed(2) }}
              </span>
            </div>
          </div>
          
          <div class="action-buttons">
            <button @click="startTeaching" :disabled="isOptimizing">开始示教</button>
            <button @click="stopTeaching" :disabled="!isTeaching || isOptimizing">停止示教</button>
            <button @click="startOptimization" :disabled="isOptimizing || trajectory.points.length < 2">
              {{ isOptimizing ? '优化中...' : '优化轨迹' }}
            </button>
            <button @click="cancelOptimization" v-if="isOptimizing">
              取消优化
            </button>
            <button @click="saveTrajectory" :disabled="isOptimizing || trajectory.points.length < 2">
              保存轨迹
            </button>
            <button @click="playTrajectory" :disabled="isOptimizing || trajectory.points.length < 2">
              播放轨迹
            </button>
          </div>
        </div>
      </div>
      
      <div class="side-panel">
        <div class="panel-section">
          <h3>存储的轨迹</h3>
          <div class="trajectory-list">
            <div v-for="t in savedTrajectories" :key="t.id" class="trajectory-item">
              <div class="trajectory-info">
                <strong>{{ t.name }}</strong>
                <span>v{{ t.version }} · {{ new Date(t.createdAt).toLocaleDateString() }}</span>
              </div>
              <div class="trajectory-actions">
                <button @click="loadTrajectory(t)">加载</button>
                <button @click="deleteTrajectory(t.id)">删除</button>
              </div>
            </div>
            <div v-if="savedTrajectories.length === 0" class="empty">
              暂无保存的轨迹
            </div>
          </div>
        </div>
        
        <div class="panel-section">
          <h3>优化目标权重</h3>
          <div class="weight-controls">
            <div v-for="obj in optimizationObjectives" :key="obj.type" class="weight-control">
              <label>{{ getObjectiveLabel(obj.type) }}:</label>
              <input type="range" v-model.number="obj.weight" min="0" max="2" step="0.1">
              <span>{{ obj.weight.toFixed(1) }}</span>
            </div>
          </div>
        </div>
        
        <div v-if="isOptimizing" class="panel-section">
          <h3>优化进度</h3>
          <div class="progress">
            <div class="progress-bar" :style="{ width: optimizationProgress + '%' }"></div>
          </div>
          <div class="progress-stats">
            <span>迭代: {{ optimizationIteration }}</span>
          </div>
        </div>
      </div>
    </main>
  </div>
</template>

<script setup lang="ts">
import { ref, onMounted, onUnmounted, computed } from 'vue'
import { InverseKinematics } from './core/InverseKinematics'
import { TorqueHeatmapRenderer } from './core/TorqueHeatmapRenderer'
import { KineticEnergyTracker } from './core/KineticEnergyTracker'
import { TrajectoryStorage } from './core/TrajectoryStorage'
import type { JointState, Pose, Trajectory, OptimizationObjective, RobotConfig } from './types'

const robotConfig: RobotConfig = {
  jointCount: 4,
  linkLengths: [1, 1, 0.8, 0.6],
  jointLimits: [
    [-Math.PI, Math.PI],
    [-Math.PI, Math.PI],
    [-Math.PI * 0.8, Math.PI * 0.8],
    [-Math.PI * 0.9, Math.PI * 0.9]
  ],
  torqueLimits: [
    [-5, 5],
    [-4, 4],
    [-3, 3],
    [-2, 2]
  ]
}

const jointStates = ref<JointState[]>([
  { angle: 0.3, torque: 0, angularVelocity: 0 },
  { angle: -0.5, torque: 0, angularVelocity: 0 },
  { angle: 0.4, torque: 0, angularVelocity: 0 },
  { angle: -0.2, torque: 0, angularVelocity: 0 }
])

const canvasRef = ref<HTMLCanvasElement | null>(null)
let ikSolver: InverseKinematics
let renderer: TorqueHeatmapRenderer
let energyTracker: KineticEnergyTracker
let storage: TrajectoryStorage
let resizeObserver: ResizeObserver | null = null
let currentWorker: Worker | null = null

const isTeaching = ref(false)
const isOptimizing = ref(false)
const optimizationProgress = ref(0)
const optimizationIteration = ref(0)
const MAX_TEACHING_POINTS = 100
const trajectory = ref<Trajectory>({
  id: '',
  name: '新轨迹',
  version: 1,
  createdAt: Date.now(),
  updatedAt: Date.now(),
  points: []
})

const savedTrajectories = ref<Trajectory[]>([])
const optimizationObjectives = ref<OptimizationObjective[]>([
  { type: 'distance', weight: 1.0 },
  { type: 'energy', weight: 1.0 },
  { type: 'smoothness', weight: 0.8 }
])

let animationId: number
let teachingInterval: number
let playbackIndex = 0

const totalEnergy = computed(() => trajectory.value.points.length > 0
  ? trajectory.value.points.reduce((sum, p) => sum + p.kineticEnergy, 0)
  : null)

const peakEnergy = computed(() => trajectory.value.points.length > 0
  ? Math.max(...trajectory.value.points.map(p => p.kineticEnergy))
  : null)

function updateRobot() {
  const updatedJoints = ikSolver.computeTorques(jointStates.value, 1.0)
  jointStates.value = updatedJoints
  renderer.render(jointStates.value)
  
  if (isTeaching.value && trajectory.value.points.length < MAX_TEACHING_POINTS) {
    const pose = ikSolver.forwardKinematics(jointStates.value)
    const point = energyTracker.addPoint(Date.now(), pose, [...jointStates.value])
    trajectory.value.points.push(point)
  }
}

function resizeCanvas() {
  const canvas = canvasRef.value
  if (!canvas || !renderer) return
  
  const container = canvas.parentElement
  if (!container) return
  
  const rect = container.getBoundingClientRect()
  const dpr = window.devicePixelRatio || 1
  
  canvas.width = rect.width * dpr
  canvas.height = rect.height * dpr
  canvas.style.width = rect.width + 'px'
  canvas.style.height = rect.height + 'px'
  
  renderer.resize(canvas.width, canvas.height)
  renderer.render(jointStates.value)
}

function getTorqueColor(torque: number, jointIndex: number): string {
  const maxTorque = Math.abs(robotConfig.torqueLimits[jointIndex][1])
  const normalized = Math.min(Math.abs(torque) / maxTorque, 1)
  const hue = (1 - normalized) * 120
  return `hsl(${hue}, 80%, 45%)`
}

function getObjectiveLabel(type: string): string {
  const labels: Record<string, string> = {
    distance: '路径距离',
    energy: '动能消耗',
    smoothness: '运动平滑度'
  }
  return labels[type] || type
}

function startTeaching() {
  isTeaching.value = true
  energyTracker.clear()
  trajectory.value = {
    id: crypto.randomUUID(),
    name: '示教轨迹 ' + new Date().toLocaleTimeString(),
    version: 1,
    createdAt: Date.now(),
    updatedAt: Date.now(),
    points: []
  }
}

function stopTeaching() {
  isTeaching.value = false
}

async function startOptimization() {
  if (trajectory.value.points.length < 2) return
  
  isOptimizing.value = true
  optimizationProgress.value = 0
  optimizationIteration.value = 0
  
  // 如果有旧的 Worker，先终止它
  if (currentWorker) {
    currentWorker.terminate()
  }
  
  try {
    currentWorker = new Worker(new URL('./workers/trajectoryOptimizer.worker.ts', import.meta.url), {
      type: 'module'
    })
    
    currentWorker.onerror = (error) => {
      console.error('Worker error:', error)
      isOptimizing.value = false
      if (currentWorker) {
        currentWorker.terminate()
        currentWorker = null
      }
    }
    
    currentWorker.onmessage = (e: any) => {
      if (e.data.type === 'progress') {
        optimizationIteration.value = e.data.iteration
        optimizationProgress.value = (e.data.iteration / 200) * 100
      } else if (e.data.type === 'result') {
        trajectory.value = e.data.result.trajectory
        isOptimizing.value = false
        if (currentWorker) {
          currentWorker.terminate()
          currentWorker = null
        }
      }
    }
    
    currentWorker.postMessage({
      type: 'optimize',
      initialTrajectory: trajectory.value,
      objectives: optimizationObjectives.value,
      config: robotConfig
    })
  } catch (error) {
    console.error('Failed to start optimization:', error)
    isOptimizing.value = false
    if (currentWorker) {
      currentWorker.terminate()
      currentWorker = null
    }
  }
}

function cancelOptimization() {
  isOptimizing.value = false
  if (currentWorker) {
    currentWorker.terminate()
    currentWorker = null
  }
}

async function saveTrajectory() {
  if (trajectory.value.points.length < 2) return
  
  await storage.save({
    ...trajectory.value,
    id: crypto.randomUUID(),
    createdAt: Date.now(),
    updatedAt: Date.now()
  })
  await loadSavedTrajectories()
}

async function loadTrajectory(t: Trajectory) {
  trajectory.value = { ...t }
  if (t.points.length > 0) {
    jointStates.value = t.points[0].jointStates.map(js => ({ ...js }))
    updateRobot()
  }
}

async function deleteTrajectory(id: string) {
  await storage.delete(id)
  await loadSavedTrajectories()
}

async function loadSavedTrajectories() {
  savedTrajectories.value = await storage.getAll()
}

async function playTrajectory() {
  if (trajectory.value.points.length < 2) return
  
  playbackIndex = 0
  function playNext() {
    if (playbackIndex >= trajectory.value.points.length) return
    
    const point = trajectory.value.points[playbackIndex]
    jointStates.value = point.jointStates.map(js => ({ ...js }))
    updateRobot()
    playbackIndex++
    
    if (playbackIndex < trajectory.value.points.length) {
      setTimeout(playNext, 50)
    }
  }
  playNext()
}

function animate() {
  updateRobot()
  animationId = requestAnimationFrame(animate)
}

onMounted(async () => {
  ikSolver = new InverseKinematics(robotConfig)
  energyTracker = new KineticEnergyTracker(robotConfig)
  storage = new TrajectoryStorage()
  await storage.init()
  
  const canvas = canvasRef.value
  if (canvas) {
    renderer = new TorqueHeatmapRenderer(canvas, robotConfig)
    renderer.render(jointStates.value)
    
    // 设置 ResizeObserver
    resizeObserver = new ResizeObserver(() => {
      resizeCanvas()
    })
    resizeObserver.observe(canvas.parentElement!)
    
    // 初始调整尺寸
    setTimeout(resizeCanvas, 100)
  }
  
  await loadSavedTrajectories()
  animate()
  
  // 监听窗口大小变化
  window.addEventListener('resize', resizeCanvas)
})

onUnmounted(() => {
  if (animationId) cancelAnimationFrame(animationId)
  if (teachingInterval) clearInterval(teachingInterval)
  if (resizeObserver) resizeObserver.disconnect()
  if (currentWorker) currentWorker.terminate()
  window.removeEventListener('resize', resizeCanvas)
})
</script>

<style scoped>
.app {
  height: 100vh;
  display: flex;
  flex-direction: column;
  background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);
  font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
}

.header {
  background: rgba(255, 255, 255, 0.95);
  padding: 1rem 2rem;
  display: flex;
  justify-content: space-between;
  align-items: center;
  box-shadow: 0 2px 10px rgba(0,0,0,0.1);
}

.header h1 {
  margin: 0;
  font-size: 1.5rem;
  color: #333;
}

.header-stats {
  display: flex;
  gap: 2rem;
  font-weight: 500;
  color: #555;
}

.main {
  flex: 1;
  display: flex;
  padding: 1.5rem;
  gap: 1.5rem;
  overflow: hidden;
}

.viewer-panel {
  flex: 1;
  background: white;
  border-radius: 12px;
  box-shadow: 0 8px 32px rgba(0,0,0,0.15);
  overflow: hidden;
  display: flex;
  flex-direction: column;
}

.canvas {
  flex: 1;
  width: 100%;
  display: block;
}

.control-panel {
  padding: 1.5rem;
  background: #f8f9fa;
  border-top: 1px solid #e0e0e0;
}

.control-header {
  margin-bottom: 1rem;
}

.trajectory-status {
  padding: 0.5rem 1rem;
  background: white;
  border-radius: 8px;
  font-size: 0.9rem;
}

.teaching-indicator {
  color: #667eea;
  font-weight: 600;
  animation: pulse 1.5s ease-in-out infinite;
}

.teaching-indicator .point-count {
  color: #888;
  font-weight: 400;
}

.trajectory-info {
  color: #555;
}

@keyframes pulse {
  0%, 100% { opacity: 1; }
  50% { opacity: 0.6; }
}

.joint-controls {
  display: grid;
  grid-template-columns: repeat(2, 1fr);
  gap: 1rem;
  margin-bottom: 1.5rem;
}

.joint-control {
  display: flex;
  align-items: center;
  gap: 0.75rem;
  padding: 0.75rem;
  background: white;
  border-radius: 8px;
  box-shadow: 0 2px 4px rgba(0,0,0,0.05);
}

.joint-control label {
  font-weight: 600;
  color: #444;
  min-width: 70px;
}

.joint-control input[type="range"] {
  flex: 1;
}

.joint-control .torque {
  font-weight: 600;
  font-size: 0.9rem;
  min-width: 80px;
  text-align: right;
}

.action-buttons {
  display: flex;
  gap: 0.75rem;
  flex-wrap: wrap;
}

.action-buttons button {
  padding: 0.75rem 1.5rem;
  border: none;
  border-radius: 8px;
  font-weight: 600;
  cursor: pointer;
  transition: all 0.2s;
  background: #667eea;
  color: white;
}

.action-buttons button:hover:not(:disabled) {
  transform: translateY(-2px);
  box-shadow: 0 4px 12px rgba(102, 126, 234, 0.4);
}

.action-buttons button:disabled {
  background: #ccc;
  cursor: not-allowed;
}

.side-panel {
  width: 340px;
  display: flex;
  flex-direction: column;
  gap: 1rem;
  overflow-y: auto;
}

.panel-section {
  background: white;
  border-radius: 12px;
  padding: 1.25rem;
  box-shadow: 0 8px 32px rgba(0,0,0,0.15);
}

.panel-section h3 {
  margin: 0 0 1rem 0;
  font-size: 1.1rem;
  color: #333;
}

.trajectory-list {
  max-height: 300px;
  overflow-y: auto;
}

.trajectory-item {
  padding: 0.75rem;
  background: #f8f9fa;
  border-radius: 8px;
  margin-bottom: 0.5rem;
}

.trajectory-info {
  display: flex;
  flex-direction: column;
  gap: 0.25rem;
  margin-bottom: 0.5rem;
}

.trajectory-info strong {
  color: #333;
}

.trajectory-info span {
  font-size: 0.85rem;
  color: #666;
}

.trajectory-actions {
  display: flex;
  gap: 0.5rem;
}

.trajectory-actions button {
  padding: 0.4rem 0.8rem;
  border: none;
  border-radius: 6px;
  font-size: 0.85rem;
  cursor: pointer;
  background: #e9ecef;
  color: #495057;
}

.trajectory-actions button:hover {
  background: #dee2e6;
}

.empty {
  text-align: center;
  color: #999;
  padding: 2rem;
}

.weight-controls {
  display: flex;
  flex-direction: column;
  gap: 1rem;
}

.weight-control {
  display: flex;
  align-items: center;
  gap: 0.75rem;
}

.weight-control label {
  min-width: 80px;
  font-weight: 500;
  color: #444;
}

.weight-control input[type="range"] {
  flex: 1;
}

.progress {
  height: 8px;
  background: #e9ecef;
  border-radius: 4px;
  overflow: hidden;
  margin-bottom: 0.75rem;
}

.progress-bar {
  height: 100%;
  background: linear-gradient(90deg, #667eea, #764ba2);
  transition: width 0.3s;
}

.progress-stats {
  text-align: center;
  color: #666;
  font-size: 0.9rem;
}
</style>
