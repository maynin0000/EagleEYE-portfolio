import { io, type Socket } from 'socket.io-client'
import { TOKEN_KEY } from '@/services/api'
import type { RealtimeEnvelope } from '@/types/patrol'

export type MonitoringMessageHandler = (message: RealtimeEnvelope) => void

export function connectMonitoring(onMessage: MonitoringMessageHandler): Socket {
  const socket = io({ path: '/ws/monitoring', transports: ['websocket'], autoConnect: false })

  socket.on('connect', () => {
    socket.send({
      type: 'auth',
      data: { access_token: sessionStorage.getItem(TOKEN_KEY) ?? '' },
    })
  })
  socket.on('message', onMessage)
  socket.connect()
  return socket
}
