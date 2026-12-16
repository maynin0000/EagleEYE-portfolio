import { EventEmitter } from 'node:events';

export const realtimeEvents = new EventEmitter();
realtimeEvents.setMaxListeners(20);

export function commandCreated(commandId: string): void {
  realtimeEvents.emit('command.created', commandId);
}

export function monitoringChanged(type: string, data: unknown): void {
  realtimeEvents.emit('monitoring.changed', { type, data });
}
