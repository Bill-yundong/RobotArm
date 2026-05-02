import type { JointState, RobotConfig } from '@/types'

const vertexShaderSource = `
  attribute vec2 a_position;
  attribute float a_torque;
  attribute float a_normalizedTorque;
  varying float v_torque;
  varying float v_normalizedTorque;
  uniform mat3 u_transform;
  
  void main() {
    vec3 pos = u_transform * vec3(a_position, 1.0);
    gl_Position = vec4(pos.xy, 0.0, 1.0);
    v_torque = a_torque;
    v_normalizedTorque = a_normalizedTorque;
  }
`

const fragmentShaderSource = `
  precision mediump float;
  varying float v_torque;
  varying float v_normalizedTorque;
  
  vec3 getHeatmapColor(float value) {
    value = clamp(value, 0.0, 1.0);
    vec3 c1 = vec3(0.0, 0.0, 1.0);
    vec3 c2 = vec3(0.0, 1.0, 1.0);
    vec3 c3 = vec3(0.0, 1.0, 0.0);
    vec3 c4 = vec3(1.0, 1.0, 0.0);
    vec3 c5 = vec3(1.0, 0.0, 0.0);
    
    if (value < 0.25) {
      return mix(c1, c2, value / 0.25);
    } else if (value < 0.5) {
      return mix(c2, c3, (value - 0.25) / 0.25);
    } else if (value < 0.75) {
      return mix(c3, c4, (value - 0.5) / 0.25);
    } else {
      return mix(c4, c5, (value - 0.75) / 0.25);
    }
  }
  
  void main() {
    vec3 color = getHeatmapColor(v_normalizedTorque);
    gl_FragColor = vec4(color, 0.85);
  }
`

export class TorqueHeatmapRenderer {
  private gl: WebGLRenderingContext
  private program: WebGLProgram
  private positionBuffer: WebGLBuffer
  private torqueBuffer: WebGLBuffer
  private normalizedTorqueBuffer: WebGLBuffer
  private config: RobotConfig

  constructor(canvas: HTMLCanvasElement, config: RobotConfig) {
    this.config = config
    this.gl = canvas.getContext('webgl')!
    this.program = this.createProgram()
    this.positionBuffer = this.gl.createBuffer()!
    this.torqueBuffer = this.gl.createBuffer()!
    this.normalizedTorqueBuffer = this.gl.createBuffer()!
    this.setupViewport()
  }

  private createProgram(): WebGLProgram {
    const vertexShader = this.createShader(this.gl.VERTEX_SHADER, vertexShaderSource)
    const fragmentShader = this.createShader(this.gl.FRAGMENT_SHADER, fragmentShaderSource)
    const program = this.gl.createProgram()!
    this.gl.attachShader(program, vertexShader)
    this.gl.attachShader(program, fragmentShader)
    this.gl.linkProgram(program)
    return program
  }

  private createShader(type: number, source: string): WebGLShader {
    const shader = this.gl.createShader(type)!
    this.gl.shaderSource(shader, source)
    this.gl.compileShader(shader)
    return shader
  }

  private setupViewport() {
    const width = this.gl.canvas.width
    const height = this.gl.canvas.height
    this.gl.viewport(0, 0, width, height)
    this.gl.clearColor(0.95, 0.95, 0.95, 1.0)
  }

  render(jointStates: JointState[]) {
    this.gl.clear(this.gl.COLOR_BUFFER_BIT)
    this.gl.useProgram(this.program)

    const { positions, torques, normalizedTorques } = this.createGeometry(jointStates)

    this.bindAttribute('a_position', positions, 2)
    this.bindAttribute('a_torque', torques, 1)
    this.bindAttribute('a_normalizedTorque', normalizedTorques, 1)

    const transform = this.gl.getUniformLocation(this.program, 'u_transform')
    const scale = 0.4
    this.gl.uniformMatrix3fv(transform, false, [
      scale, 0, 0,
      0, scale, 0,
      0, 0, 1
    ])

    this.gl.enable(this.gl.BLEND)
    this.gl.blendFunc(this.gl.SRC_ALPHA, this.gl.ONE_MINUS_SRC_ALPHA)
    this.gl.drawArrays(this.gl.TRIANGLES, 0, positions.length / 2)
  }

  private createGeometry(jointStates: JointState[]) {
    const positions: number[] = []
    const torques: number[] = []
    const normalizedTorques: number[] = []

    let x = 0, y = 0, angle = 0
    const maxTorque = Math.max(...this.config.torqueLimits.map(t => Math.abs(t[1])))

    for (let i = 0; i < jointStates.length; i++) {
      const joint = jointStates[i]
      const length = this.config.linkLengths[i]
      const width = 0.15

      const normalized = Math.abs(joint.torque) / maxTorque

      const nextAngle = angle + joint.angle
      const x1 = x
      const y1 = y
      const x2 = x + length * Math.cos(nextAngle)
      const y2 = y + length * Math.sin(nextAngle)

      const dx = x2 - x1
      const dy = y2 - y1
      const perpX = -dy * width / 2
      const perpY = dx * width / 2

      positions.push(
        x1 - perpX, y1 - perpY,
        x1 + perpX, y1 + perpY,
        x2 - perpX, y2 - perpY,
        x1 + perpX, y1 + perpY,
        x2 + perpX, y2 + perpY,
        x2 - perpX, y2 - perpY
      )

      for (let j = 0; j < 6; j++) {
        torques.push(joint.torque)
        normalizedTorques.push(normalized)
      }

      const jointRadius = 0.12
      for (let a = 0; a < Math.PI * 2; a += 0.3) {
        positions.push(
          x1, y1,
          x1 + Math.cos(a) * jointRadius, y1 + Math.sin(a) * jointRadius,
          x1 + Math.cos(a + 0.3) * jointRadius, y1 + Math.sin(a + 0.3) * jointRadius
        )
        for (let j = 0; j < 3; j++) {
          torques.push(joint.torque)
          normalizedTorques.push(normalized)
        }
      }

      x = x2
      y = y2
      angle = nextAngle
    }

    return { positions, torques, normalizedTorques }
  }

  private bindAttribute(name: string, data: number[], size: number) {
    const location = this.gl.getAttribLocation(this.program, name)
    const buffer = name === 'a_position' ? this.positionBuffer :
                   name === 'a_torque' ? this.torqueBuffer : this.normalizedTorqueBuffer
    this.gl.bindBuffer(this.gl.ARRAY_BUFFER, buffer)
    this.gl.bufferData(this.gl.ARRAY_BUFFER, new Float32Array(data), this.gl.DYNAMIC_DRAW)
    this.gl.enableVertexAttribArray(location)
    this.gl.vertexAttribPointer(location, size, this.gl.FLOAT, false, 0, 0)
  }

  resize(width: number, height: number) {
    this.gl.canvas.width = width
    this.gl.canvas.height = height
    this.setupViewport()
  }
}
