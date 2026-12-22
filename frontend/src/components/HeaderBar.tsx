import { AlertOctagon, Cpu, Play, Radar, Radio, RotateCcw, Square, Terminal } from 'lucide-react';
import { cn, fmtNum, getConnectionBadge, getRobotStateStyle } from '../lib/utils';
import { robotStore, useRobotSnapshot } from '../store/robotStore';
import { StatusPill } from './ui/Panel';

export function HeaderBar({
  activeTab,
  onTabChange,
}: {
  activeTab: string;
  onTabChange: (tab: string) => void;
}) {
  const snap = useRobotSnapshot();
  const conn = snap?.connection;
  const tel = snap?.telemetry;
  const sourceMode = snap?.source_mode ?? 'hardware';
  const badge = conn ? getConnectionBadge(conn.state) : { label: 'BACKEND OFFLINE', tone: 'red' as const };
  const isRunning = tel?.running === 1;
  const isOperational = sourceMode === 'simulator' || conn?.state === 'CONNECTED' || conn?.state === 'PORT_OPEN_NO_DATA' || conn?.state === 'STALE';

  const send = (cmd: string) => {
    void robotStore.sendCommand(cmd).catch(() => {});
  };

  const tabs = [
    { id: 'cockpit', label: 'Live Cockpit' },
    { id: 'path', label: 'Path Map & CSV' },
    { id: 'charts', label: 'Telemetry Charts (8)' },
    { id: 'tuning', label: 'Parameters & Control' },
    { id: 'logs', label: 'Diagnostics & Logs' },
  ];

  return (
    <header className="sticky top-0 z-30 border-b border-slate-800 bg-[#090e17]/95 backdrop-blur">
      {sourceMode === 'simulator' && (
        <div className="flex items-center justify-center gap-2 border-b border-violet-500/35 bg-violet-950/70 px-4 py-1 text-[11px] font-medium text-violet-200">
          <Terminal className="h-3.5 w-3.5 text-violet-300" />
          <span>
            SIMULATOR MODE ACTIVE — Displaying physics simulation telemetry (NOT connected to physical STM32 hardware)
          </span>
        </div>
      )}

      <div className="mx-auto flex max-w-[1680px] flex-wrap items-center justify-between gap-3 px-4 py-2.5">
        {/* Brand & Connection */}
        <div className="flex flex-wrap items-center gap-3">
          <div className="flex items-center gap-2.5">
            <div className="flex h-8 w-8 items-center justify-center rounded-md border border-cyan-500/30 bg-cyan-500/10 text-cyan-300">
              <Cpu className="h-4 w-4" />
            </div>
            <div>
              <div className="flex items-center gap-2">
                <span className="text-sm font-semibold tracking-tight text-slate-100">
                  LINE_FOLLOWY // G474RE
                </span>
                <span className="hidden rounded border border-slate-700/80 bg-slate-900 px-1.5 py-0.5 font-mono text-[10px] text-slate-400 sm:inline">
                  200 Hz PD
                </span>
              </div>
              <div className="flex items-center gap-2 text-[11px] text-slate-400">
                <span className="font-mono">{conn?.serial_port ?? '/tmp/cu.c3-ble'}</span>
                <span>•</span>
                <span className="tabular-nums font-mono">
                  {conn ? `${conn.telemetry_hz.toFixed(1)} Hz` : '0.0 Hz'}
                </span>
                {conn?.telemetry_age_ms !== null && conn?.telemetry_age_ms !== undefined && (
                  <>
                    <span>•</span>
                    <span className="tabular-nums font-mono">age {conn.telemetry_age_ms}ms</span>
                  </>
                )}
              </div>
            </div>
          </div>

          <StatusPill tone={badge.tone} pulse={badge.tone === 'emerald' || badge.tone === 'amber'}>
            {badge.label}
          </StatusPill>

          {tel?.robot_state && (
            <span
              className={cn(
                'rounded border px-2 py-0.5 font-mono text-[11px] font-semibold',
                getRobotStateStyle(tel.robot_state),
              )}
            >
              {tel.robot_state}
            </span>
          )}

          <span
            className={cn(
              'inline-flex items-center gap-1 rounded border px-2 py-0.5 font-mono text-[11px] font-medium tabular-nums',
              tel?.obstacle_detected === 1
                ? 'border-red-500/60 bg-red-500/20 text-red-200'
                : tel?.ultra_ok === 1
                  ? 'border-cyan-500/40 bg-cyan-500/15 text-cyan-200'
                  : 'border-slate-700/80 bg-slate-900/70 text-slate-400',
            )}
            title="HC-SR04 Ultrasonic Sensor (TRIG=PB0/A3, ECHO=PA4/A2)"
          >
            <Radar className={cn('h-3 w-3', tel?.obstacle_detected === 1 && 'animate-pulse text-red-400')} />
            {tel?.ultra_ok === 1 && tel.obstacle_cm !== null
              ? `${tel.obstacle_detected === 1 ? 'OBS ' : 'DIST '}${fmtNum(tel.obstacle_cm, 1, ' cm')}`
              : 'SONAR: —'}
          </span>
        </div>

        {/* Navigation Tabs */}
        <nav className="flex items-center gap-1 rounded-md border border-slate-800 bg-[#0b111c] p-0.5">
          {tabs.map((t) => (
            <button
              key={t.id}
              type="button"
              onClick={() => onTabChange(t.id)}
              className={cn(
                'rounded px-2.5 py-1 text-xs font-medium transition-colors',
                activeTab === t.id
                  ? 'bg-cyan-500/20 text-cyan-200 ring-1 ring-cyan-500/40'
                  : 'text-slate-400 hover:bg-slate-800/60 hover:text-slate-200',
              )}
            >
              {t.label}
            </button>
          ))}
        </nav>

        {/* Source Switch + Motion Controls + E-STOP */}
        <div className="flex flex-wrap items-center gap-2">
          {/* Hardware vs Simulator Explicit Toggle */}
          <div className="flex items-center rounded-md border border-slate-700/80 bg-[#0b111c] p-0.5 text-[11px]">
            <button
              type="button"
              onClick={() => void robotStore.switchMode('hardware')}
              className={cn(
                'flex items-center gap-1 rounded px-2 py-1 font-medium transition-colors',
                sourceMode === 'hardware'
                  ? 'bg-cyan-600/25 text-cyan-200 ring-1 ring-cyan-500/40'
                  : 'text-slate-400 hover:text-slate-200',
              )}
              title="Use real STM32 serial port (/tmp/cu.c3-ble)"
            >
              <Radio className="h-3 w-3" />
              Hardware
            </button>
            <button
              type="button"
              onClick={() => void robotStore.switchMode('simulator')}
              className={cn(
                'flex items-center gap-1 rounded px-2 py-1 font-medium transition-colors',
                sourceMode === 'simulator'
                  ? 'bg-violet-600/30 text-violet-200 ring-1 ring-violet-500/40'
                  : 'text-slate-400 hover:text-slate-200',
              )}
              title="Run virtual STM32 physics simulator"
            >
              Simulator
            </button>
          </div>

          <div className="flex items-center gap-1.5">
            <button
              type="button"
              disabled={!isOperational}
              onClick={() => send('g')}
              className={cn(
                'inline-flex items-center gap-1.5 rounded-md border px-3 py-1.5 text-xs font-semibold transition-colors',
                isOperational
                  ? isRunning && tel?.mode !== 'MANUAL'
                    ? 'border-emerald-500/40 bg-emerald-500/20 text-emerald-200'
                    : 'border-emerald-500/50 bg-emerald-600/90 text-white hover:bg-emerald-500'
                  : 'cursor-not-allowed border-slate-800 bg-slate-900 text-slate-500',
              )}
              title="Send 'g' (Go / Start Line Follow)"
            >
              <Play className="h-3.5 w-3.5" />
              START
            </button>

            <button
              type="button"
              disabled={!isOperational}
              onClick={() => send('r')}
              className={cn(
                'inline-flex items-center gap-1.5 rounded-md border px-3 py-1.5 text-xs font-semibold transition-colors',
                isOperational
                  ? tel?.robot_state === 'REVERSING'
                    ? 'border-amber-400/70 bg-amber-500/25 text-amber-200'
                    : 'border-amber-500/45 bg-amber-600/80 text-white hover:bg-amber-500'
                  : 'cursor-not-allowed border-slate-800 bg-slate-900 text-slate-500',
              )}
              title="Send 'r' (Reverse both motors — requires updated STM32 firmware or Simulator)"
            >
              <RotateCcw className="h-3.5 w-3.5" />
              REVERSE
            </button>

            <button
              type="button"
              disabled={!isOperational}
              onClick={() => send('x')}
              className={cn(
                'inline-flex items-center gap-1.5 rounded-md border px-3 py-1.5 text-xs font-semibold transition-colors',
                isOperational
                  ? 'border-slate-600 bg-slate-800 text-slate-100 hover:bg-slate-700'
                  : 'cursor-not-allowed border-slate-800 bg-slate-900 text-slate-500',
              )}
              title="Send 'x' (Stop motors)"
            >
              <Square className="h-3.5 w-3.5" />
              STOP
            </button>

            <button
              type="button"
              onClick={() => send('ESTOP')}
              className="inline-flex items-center gap-1.5 rounded-md border border-red-400/70 bg-red-600 px-3.5 py-1.5 text-xs font-bold tracking-wide text-white shadow-sm shadow-red-950/70 transition-colors hover:bg-red-500 active:scale-[0.98]"
              title="Immediate software stop (\x18x). Not a replacement for physical power cutoff."
            >
              <AlertOctagon className="h-4 w-4" />
              E-STOP
            </button>
          </div>
        </div>
      </div>

      {sourceMode === 'hardware' && conn?.protocol === 'legacy_text' && (
        <div className="border-t border-amber-500/35 bg-amber-950/50 px-4 py-1 text-center font-mono text-[11px] text-amber-200">
          Legacy STM32 firmware detected — polling IR (&apos;i&apos;) &amp; encoders (&apos;e&apos;); PD/PWM visuals are modeled from confirmed gains. Flash updated Core/Src/main.c for native 15 Hz telemetry &amp; Reverse (&apos;r&apos;).
        </div>
      )}

      {robotStore.lastCommandError && (
        <div className="border-t border-red-500/30 bg-red-950/60 px-4 py-1 text-center font-mono text-[11px] text-red-200">
          Command notice: {robotStore.lastCommandError}
        </div>
      )}
    </header>
  );
}
