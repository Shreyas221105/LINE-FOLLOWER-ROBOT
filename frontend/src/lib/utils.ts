import { clsx, type ClassValue } from 'clsx';
import { twMerge } from 'tailwind-merge';
import type { ConnectionState } from '../types/robot';

export function cn(...inputs: ClassValue[]): string {
  return twMerge(clsx(inputs));
}

export function fmtNum(val: number | null | undefined, digits = 1, suffix = ''): string {
  if (val === null || val === undefined || !Number.isFinite(val)) {
    return '—';
  }
  return `${val.toFixed(digits)}${suffix}`;
}

export function fmtInt(val: number | null | undefined, suffix = ''): string {
  if (val === null || val === undefined || !Number.isFinite(val)) {
    return '—';
  }
  return `${Math.round(val)}${suffix}`;
}

export function fmtTime(wallMs: number | null | undefined): string {
  if (!wallMs) return '—';
  const d = new Date(wallMs);
  return d.toLocaleTimeString('en-GB', { hour12: false }) + '.' + String(d.getMilliseconds()).padStart(3, '0');
}

export function getConnectionBadge(state: ConnectionState): {
  label: string;
  tone: 'emerald' | 'amber' | 'red' | 'violet';
} {
  switch (state) {
    case 'CONNECTED':
      return { label: 'OPERATIONAL', tone: 'emerald' };
    case 'PORT_OPEN_NO_DATA':
      return { label: 'PORT OPEN / NO STM32 DATA', tone: 'amber' };
    case 'STALE':
      return { label: 'TELEMETRY STALE', tone: 'amber' };
    case 'ERROR':
      return { label: 'COMM ERROR', tone: 'red' };
    case 'SIMULATOR':
      return { label: 'SIMULATOR ACTIVE', tone: 'violet' };
    case 'DISCONNECTED':
    default:
      return { label: 'BLE DISCONNECTED', tone: 'red' };
  }
}

export const STATE_ORDER = [
  'IDLE',
  'ARMING',
  'LINE_FOLLOWING',
  'TURNING_LEFT',
  'TURNING_RIGHT',
  'SHARP_TURN',
  'JUNCTION_PROBE',
  'SHARP_TURN_90_L',
  'SHARP_TURN_90_R',
  'OBSTACLE_DETECTED',
  'INTERSECTION',
  'LINE_LOST',
  'REVERSING',
  'MANUAL_FORWARD',
  'STOPPED',
  'STOPPED_ALL_BLACK',
  'COMMS_TIMEOUT',
  'SENSOR_TEST',
  'MOTOR_TEST',
  'ENCODER_TEST',
  'LEGACY_IR',
];

export function stateToCode(state: string | null): number {
  if (!state) return 0;
  const idx = STATE_ORDER.indexOf(state);
  return idx >= 0 ? idx : 0;
}

export function getRobotStateStyle(state: string | null): string {
  switch (state) {
    case 'LINE_FOLLOWING':
      return 'bg-emerald-500/15 text-emerald-300 border-emerald-500/40';
    case 'TURNING_LEFT':
    case 'TURNING_RIGHT':
      return 'bg-cyan-500/15 text-cyan-300 border-cyan-500/40';
    case 'SHARP_TURN':
    case 'JUNCTION_PROBE':
    case 'SHARP_TURN_90_L':
    case 'SHARP_TURN_90_R':
    case 'ARMING':
    case 'INTERSECTION':
    case 'REVERSING':
      return 'bg-amber-500/15 text-amber-300 border-amber-500/40';
    case 'MANUAL_FORWARD':
      return 'bg-cyan-500/15 text-cyan-300 border-cyan-500/40';
    case 'LINE_LOST':
    case 'COMMS_TIMEOUT':
    case 'STOPPED_ALL_BLACK':
    case 'OBSTACLE_DETECTED':
      return 'bg-red-500/15 text-red-300 border-red-500/40';
    case 'SENSOR_TEST':
    case 'MOTOR_TEST':
    case 'ENCODER_TEST':
      return 'bg-sky-500/15 text-sky-300 border-sky-500/40';
    case 'STOPPED':
    case 'IDLE':
    default:
      return 'bg-slate-700/40 text-slate-300 border-slate-600/50';
  }
}
