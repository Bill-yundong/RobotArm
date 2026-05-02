import type { Trajectory } from '@/types'

const DB_NAME = 'RobotArmTrajectories'
const DB_VERSION = 1
const STORE_NAME = 'trajectories'

export class TrajectoryStorage {
  private db: IDBDatabase | null = null

  async init(): Promise<void> {
    return new Promise((resolve, reject) => {
      const request = indexedDB.open(DB_NAME, DB_VERSION)
      
      request.onerror = () => reject(request.error)
      request.onsuccess = () => {
        this.db = request.result
        resolve()
      }
      
      request.onupgradeneeded = (event) => {
        const db = (event.target as IDBOpenDBRequest).result
        if (!db.objectStoreNames.contains(STORE_NAME)) {
          const store = db.createObjectStore(STORE_NAME, { keyPath: 'id' })
          store.createIndex('name', 'name', { unique: false })
          store.createIndex('createdAt', 'createdAt', { unique: false })
          store.createIndex('version', 'version', { unique: false })
        }
      }
    })
  }

  async save(trajectory: Trajectory): Promise<void> {
    if (!this.db) throw new Error('Database not initialized')
    
    return new Promise((resolve, reject) => {
      const transaction = this.db!.transaction([STORE_NAME], 'readwrite')
      const store = transaction.objectStore(STORE_NAME)
      
      const request = store.put({
        ...trajectory,
        updatedAt: Date.now()
      })
      
      request.onerror = () => reject(request.error)
      request.onsuccess = () => resolve()
    })
  }

  async get(id: string): Promise<Trajectory | null> {
    if (!this.db) throw new Error('Database not initialized')
    
    return new Promise((resolve, reject) => {
      const transaction = this.db!.transaction([STORE_NAME], 'readonly')
      const store = transaction.objectStore(STORE_NAME)
      const request = store.get(id)
      
      request.onerror = () => reject(request.error)
      request.onsuccess = () => resolve(request.result || null)
    })
  }

  async getAll(): Promise<Trajectory[]> {
    if (!this.db) throw new Error('Database not initialized')
    
    return new Promise((resolve, reject) => {
      const transaction = this.db!.transaction([STORE_NAME], 'readonly')
      const store = transaction.objectStore(STORE_NAME)
      const request = store.getAll()
      
      request.onerror = () => reject(request.error)
      request.onsuccess = () => {
        const trajectories = request.result || []
        trajectories.sort((a, b) => b.createdAt - a.createdAt)
        resolve(trajectories)
      }
    })
  }

  async getVersions(name: string): Promise<Trajectory[]> {
    if (!this.db) throw new Error('Database not initialized')
    
    const all = await this.getAll()
    return all.filter(t => t.name === name)
  }

  async delete(id: string): Promise<void> {
    if (!this.db) throw new Error('Database not initialized')
    
    return new Promise((resolve, reject) => {
      const transaction = this.db!.transaction([STORE_NAME], 'readwrite')
      const store = transaction.objectStore(STORE_NAME)
      const request = store.delete(id)
      
      request.onerror = () => reject(request.error)
      request.onsuccess = () => resolve()
    })
  }

  async createVersion(baseId: string, newName?: string): Promise<Trajectory> {
    const base = await this.get(baseId)
    if (!base) throw new Error('Base trajectory not found')
    
    const versions = await this.getVersions(base.name)
    const newVersion = Math.max(...versions.map(v => v.version)) + 1
    
    const newTrajectory: Trajectory = {
      ...base,
      id: crypto.randomUUID(),
      name: newName || base.name,
      version: newVersion,
      createdAt: Date.now(),
      updatedAt: Date.now()
    }
    
    await this.save(newTrajectory)
    return newTrajectory
  }

  async clear(): Promise<void> {
    if (!this.db) throw new Error('Database not initialized')
    
    return new Promise((resolve, reject) => {
      const transaction = this.db!.transaction([STORE_NAME], 'readwrite')
      const store = transaction.objectStore(STORE_NAME)
      const request = store.clear()
      
      request.onerror = () => reject(request.error)
      request.onsuccess = () => resolve()
    })
  }
}
