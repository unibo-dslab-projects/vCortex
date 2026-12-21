const RETRY_MS = 1000

// the backend sends the whole twin after each model run, so the last message is the state.
// null: no twin, after an empty message (new source) or a lost link (the backend may have restarted)
export function openTwinSocket(onPayload: (payload: string | null) => void): () => void {
  let socket: WebSocket | null = null
  let retry: ReturnType<typeof setTimeout> | undefined
  let closed = false

  const connect = () => {
    const url = new URL('/ws/twin', location.href)
    url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:'
    url.searchParams.set('format', 'twin-json')
    socket = new WebSocket(url)
    socket.onmessage = (event) => onPayload((event.data as string) || null)
    socket.onclose = () => {
      if (closed) return
      onPayload(null)
      retry = setTimeout(connect, RETRY_MS)
    }
  }

  connect()
  return () => {
    closed = true
    clearTimeout(retry)
    socket?.close()
  }
}
