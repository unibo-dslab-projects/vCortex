export interface Format {
  id: string
  label: string
  binary: boolean
}

export interface Settings {
  wall_height: number
  wall_height_source: 'default' | 'user'
}

export type SettingsPatch = { wall_height?: number }

export interface ModelReport {
  points_in: number
  after_outliers: number
  tilt_deg: number
  yaw_deg: number
  poses: number
  walls: number
  rooms: number
  objects: number
  duration_ms: number
}

export interface Status {
  mode: 'live' | 'offline'
  source: string
  connected: boolean
  run_id: number | null
  seq: number
  points: number
  model: ModelReport | null
  clients: { raw: number; twin: number }
}

const TOKEN_STORAGE_KEY = 'vcortex-token'

class HttpError extends Error {
  constructor(
    readonly status: number,
    message: string,
  ) {
    super(message)
  }
}

async function request<T>(path: string, init?: RequestInit): Promise<T> {
  const res = await fetch(path, init)
  if (!res.ok) {
    const body = (await res.json().catch(() => null)) as { error?: string } | null
    throw new HttpError(res.status, body?.error ?? `${res.status} ${res.statusText}`)
  }
  return (await res.json()) as T
}

export const getFormats = () => request<Format[]>('/api/formats')
export const getSettings = () => request<Settings>('/api/settings')
export const getStatus = () => request<Status>('/api/status')

const sendSettings = (patch: SettingsPatch) =>
  request<Settings>('/api/settings', {
    method: 'PUT',
    headers: {
      'Content-Type': 'application/json',
      Authorization: `Bearer ${localStorage.getItem(TOKEN_STORAGE_KEY) ?? ''}`,
    },
    body: JSON.stringify(patch),
  })

export async function putSettings(patch: SettingsPatch): Promise<Settings> {
  try {
    return await sendSettings(patch)
  } catch (error) {
    if (!(error instanceof HttpError) || error.status !== 401) throw error

    const token = prompt('Token (VCORTEX_INGEST_TOKEN in .env)')
    if (!token) throw error

    localStorage.setItem(TOKEN_STORAGE_KEY, token)
    return sendSettings(patch)
  }
}

export const downloadUrl = (formatId: string) => `/api/twin/${encodeURIComponent(formatId)}`
