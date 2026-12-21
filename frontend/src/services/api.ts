import type { Formats } from '@/types/formats'
import type { Settings } from '@/types/settings'
import type { Status } from '@/types/status'

export type { Format } from '@/types/formats'
export type { Settings } from '@/types/settings'
export type { ModelReport, Status } from '@/types/status'

export type SettingsPatch = { wall_height?: number }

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

export const getFormats = () => request<Formats>('/api/formats')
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
