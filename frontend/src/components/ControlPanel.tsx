import { AlertOctagon, ArrowDown, ArrowLeft, ArrowRight, ArrowUp, Compass, Eye, Gauge, Play, RefreshCw, RotateCcw, ShieldAlert, Square, Volume2, Wrench } from 'lucide-react';
import { cn } from '../lib/utils';
import { robotStore, useRobotSnapshot } from '../store/robotStore';
import { Panel } from './ui/Panel';

export function ControlPanel() {
  const snap = useRobotSnapshot();
  const tel = snap?.telemetry;
  const conn = snap?.connection;
  const isReady =
    snap?.source_mode === 'simulator' ||
    conn?.state === 'CONNECTED' ||
    conn?.state === 'PORT_OPEN_NO_DATA' ||
    conn?.state === 'STALE';

  const send = (cmd: string) => {
    void robotStore.sendCommand(cmd).catch(() => {});
  };

  const currentMode = tel?.mode ?? '';
  const telemEnabled = (snap?.params.confirmed?.telem_enabled ?? 1) >= 0.5;
  const fwSupportsReverse =
    snap?.source_mode === 'simulator' ||
    (snap?.params.confirmed?.reverse_speed !== null && snap?.params.confirmed?.reverse_speed !== undefined);

  return (
    <Panel
      title="Robot Command & Mode Control"
      subtitle="Mapped directly to verified STM32 UART command parser"
    >
      <div className="flex flex-col gap-3">
        {/* Primary Motion + Reverse + Prominent E-STOP */}
        <div className="grid grid-cols-2 gap-2 sm:grid-cols-4">
          <button
            type="button"
            disabled={!isReady}
            onClick={() => send('g')}
            className={cn(
              'flex items-center justify-center gap-2 rounded-md border py-2.5 text-sm font-semibold transition-colors',
              isReady
                ? 'border-emerald-500/50 bg-emerald-600/90 text-white hover:bg-emerald-500'
                : 'cursor-not-allowed border-slate-800 bg-slate-900 text-slate-500',
            )}
          >
            <Play className="h-4 w-4" />
            START (g)
          </button>

          <button
            type="button"
            disabled={!isReady}
            onClick={() => send('r')}
            className={cn(
              'flex items-center justify-center gap-2 rounded-md border py-2.5 text-sm font-semibold transition-colors',
              isReady
                ? tel?.robot_state === 'REVERSING'
                  ? 'border-amber-400 bg-amber-500/35 text-amber-100'
                  : 'border-amber-500/50 bg-amber-600/85 text-white hover:bg-amber-500'
                : 'cursor-not-allowed border-slate-800 bg-slate-900 text-slate-500',
            )}
            title={
              fwSupportsReverse
                ? 'Drive both motors in reverse at Reverse Speed (r)'
                : 'Requires reflashing updated Core/Src/main.c to STM32'
            }
          >
            <ArrowDown className="h-4 w-4" />
            REVERSE (r)
          </button>

          <button
            type="button"
            disabled={!isReady}
            onClick={() => send('x')}
            className={cn(
              'flex items-center justify-center gap-2 rounded-md border py-2.5 text-sm font-semibold transition-colors',
              isReady
                ? 'border-slate-600 bg-slate-800 text-slate-100 hover:bg-slate-700'
                : 'cursor-not-allowed border-slate-800 bg-slate-900 text-slate-500',
            )}
          >
            <Square className="h-4 w-4" />
            STOP (x)
          </button>

          <button
            type="button"
            onClick={() => send('ESTOP')}
            className="flex items-center justify-center gap-2 rounded-md border border-red-400/70 bg-red-600 py-2.5 text-sm font-bold tracking-wide text-white shadow-sm hover:bg-red-500"
          >
            <AlertOctagon className="h-4 w-4" />
            E-STOP
          </button>
        </div>

        {!fwSupportsReverse && conn?.state === 'CONNECTED' && (
          <div className="flex items-center gap-2 rounded border border-cyan-500/35 bg-cyan-950/30 px-3 py-1.5 text-[11px] text-cyan-200">
            <ShieldAlert className="h-4 w-4 shrink-0 text-cyan-400" />
            <span>
              Your STM32 is running the pre-Reverse firmware build (no <code>reverse_speed</code> param reported). Reflash <code>Core/Src/main.c</code> via STM32CubeIDE to enable hardware <strong>REVERSE (r)</strong> (or test reverse right now in Simulator / Motor Test Mode 1 step T3).
            </span>
          </div>
        )}

        <div className="flex items-center gap-2 rounded border border-amber-500/30 bg-amber-950/20 px-3 py-1.5 text-[11px] text-amber-200/90">
          <ShieldAlert className="h-4 w-4 shrink-0 text-amber-400" />
          <span>
            Safety notice: Software E-STOP immediately transmits <code>\x18x</code> to stop PWM outputs, but is{' '}
            <strong>not</strong> a replacement for a physical battery / motor-power cutoff switch.
          </span>
        </div>

        {/* Manual Reverse / Forward / Spin Jog Controls */}
        <div className="rounded-md border border-slate-800/80 bg-[#0b111c] p-2.5">
          <div className="mb-1.5 text-[10px] font-semibold tracking-wider text-slate-400 uppercase">
            Manual Drive &amp; Reverse Controls (requires updated firmware or Simulator)
          </div>
          <div className="grid grid-cols-2 gap-2 sm:grid-cols-5">
            <button
              type="button"
              disabled={!isReady}
              onClick={() => send('f')}
              className="inline-flex items-center justify-center gap-1.5 rounded border border-cyan-500/40 bg-cyan-500/15 px-2.5 py-1.5 text-xs font-medium text-cyan-200 hover:bg-cyan-500/25 disabled:opacity-40"
            >
              <ArrowUp className="h-3.5 w-3.5" />
              Forward (f)
            </button>
            <button
              type="button"
              disabled={!isReady}
              onClick={() => send('r')}
              className={cn(
                'inline-flex items-center justify-center gap-1.5 rounded border px-2.5 py-1.5 text-xs font-semibold disabled:opacity-40',
                tel?.robot_state === 'REVERSING'
                  ? 'border-amber-400 bg-amber-500/30 text-amber-100'
                  : 'border-amber-500/45 bg-amber-500/15 text-amber-200 hover:bg-amber-500/25',
              )}
            >
              <ArrowDown className="h-3.5 w-3.5" />
              Reverse (r)
            </button>
            <button
              type="button"
              disabled={!isReady}
              onClick={() => send(':DRIVE -100,-100')}
              className="inline-flex items-center justify-center gap-1.5 rounded border border-amber-500/45 bg-amber-950/50 px-2.5 py-1.5 text-xs font-semibold text-amber-200 hover:bg-amber-900/50 disabled:opacity-40"
              title="Full 100% reverse torque test (:DRIVE -100,-100)"
            >
              <ArrowDown className="h-3.5 w-3.5" />
              Rev 100%
            </button>
            <button
              type="button"
              disabled={!isReady}
              onClick={() => send(':DRIVE -55,55')}
              className="inline-flex items-center justify-center gap-1.5 rounded border border-slate-700 bg-slate-900 px-2.5 py-1.5 text-xs text-slate-200 hover:bg-slate-800 disabled:opacity-40"
            >
              <ArrowLeft className="h-3.5 w-3.5" />
              Spin Left
            </button>
            <button
              type="button"
              disabled={!isReady}
              onClick={() => send(':DRIVE 55,-55')}
              className="inline-flex items-center justify-center gap-1.5 rounded border border-slate-700 bg-slate-900 px-2.5 py-1.5 text-xs text-slate-200 hover:bg-slate-800 disabled:opacity-40"
            >
              <ArrowRight className="h-3.5 w-3.5" />
              Spin Right
            </button>
          </div>
        </div>

        {/* Simulator-only Ultrasonic Obstacle Test Controls */}
        {snap?.source_mode === 'simulator' && (
          <div className="flex flex-wrap items-center justify-between gap-2 rounded-md border border-violet-500/35 bg-violet-950/25 px-3 py-2 text-xs">
            <span className="font-medium text-violet-200">
              Simulator Ultrasonic Test (A3/A2):
            </span>
            <div className="flex items-center gap-2">
              <button
                type="button"
                onClick={() => send(':OBS 12')}
                className="rounded border border-red-500/50 bg-red-500/20 px-2.5 py-1 font-mono text-[11px] font-semibold text-red-200 hover:bg-red-500/30"
              >
                Place Obstacle (12 cm)
              </button>
              <button
                type="button"
                onClick={() => send(':OBS CLEAR')}
                className="rounded border border-emerald-500/40 bg-emerald-500/15 px-2.5 py-1 font-mono text-[11px] font-semibold text-emerald-200 hover:bg-emerald-500/25"
              >
                Clear Path (115 cm)
              </button>
            </div>
          </div>
        )}

        {/* Operating Modes */}
        <div>
          <div className="mb-1.5 text-[10px] font-semibold tracking-wider text-slate-400 uppercase">
            Operating Mode Selection
          </div>
          <div className="grid grid-cols-2 gap-2 sm:grid-cols-4">
            {[
              { cmd: '3', mode: 'LINE_FOLLOW', label: 'Line Follow Mode (3)', icon: Compass },
              { cmd: '0', mode: 'SENSOR_TEST', label: 'Sensor Test (0)', icon: Eye },
              { cmd: '1', mode: 'MOTOR_TEST', label: 'Motor Test (1)', icon: Wrench },
              { cmd: '2', mode: 'ENCODER_TEST', label: 'Encoder Test (2)', icon: Gauge },
            ].map((item) => {
              const Icon = item.icon;
              const active = currentMode === item.mode;
              return (
                <button
                  key={item.cmd}
                  type="button"
                  disabled={!isReady}
                  onClick={() => send(item.cmd)}
                  className={cn(
                    'flex items-center justify-center gap-1.5 rounded border px-2.5 py-2 text-xs font-medium transition-colors',
                    active
                      ? 'border-cyan-500/50 bg-cyan-500/20 text-cyan-200'
                      : isReady
                        ? 'border-slate-700 bg-[#0b111c] text-slate-300 hover:bg-slate-800'
                        : 'cursor-not-allowed border-slate-800 bg-slate-900 text-slate-600',
                  )}
                >
                  <Icon className="h-3.5 w-3.5" />
                  {item.label}
                </button>
              );
            })}
          </div>
        </div>

        {/* Motor Test Step Warning */}
        {currentMode === 'MOTOR_TEST' && (
          <div className="flex flex-wrap items-center justify-between gap-2 rounded border border-amber-500/40 bg-amber-950/30 px-3 py-2 text-xs text-amber-200">
            <span>
              <strong>MOTOR TEST MODE (1):</strong> Ensure robot drive wheels are raised off the ground before triggering next step (T0..T4).
            </span>
            <button
              type="button"
              disabled={!isReady}
              onClick={() => send('g')}
              className="rounded border border-amber-400/50 bg-amber-500/25 px-2.5 py-1 font-mono text-xs font-semibold text-amber-100 hover:bg-amber-500/35"
            >
              Run Next Motor Test Step (g)
            </button>
          </div>
        )}

        {/* Diagnostic & Telemetry Commands */}
        <div className="grid grid-cols-2 gap-2 sm:grid-cols-6">
          <button
            type="button"
            disabled={!isReady}
            onClick={() => send('?')}
            className="flex items-center justify-center gap-1.5 rounded border border-slate-700 bg-[#0b111c] px-2.5 py-1.5 text-xs text-slate-200 hover:bg-slate-800 disabled:opacity-40"
          >
            <RefreshCw className="h-3.5 w-3.5" />
            Read Params (?)
          </button>
          <button
            type="button"
            disabled={!isReady}
            onClick={() => send('c')}
            className="flex items-center justify-center gap-1.5 rounded border border-slate-700 bg-[#0b111c] px-2.5 py-1.5 text-xs text-slate-200 hover:bg-slate-800 disabled:opacity-40"
          >
            <RotateCcw className="h-3.5 w-3.5" />
            Reset Encoders (c)
          </button>
          <button
            type="button"
            disabled={!isReady}
            onClick={() => send('e')}
            className="rounded border border-slate-700 bg-[#0b111c] px-2.5 py-1.5 text-xs text-slate-200 hover:bg-slate-800 disabled:opacity-40"
          >
            Read Encoders (e)
          </button>
          <button
            type="button"
            disabled={!isReady}
            onClick={() => send('i')}
            className="rounded border border-slate-700 bg-[#0b111c] px-2.5 py-1.5 text-xs text-slate-200 hover:bg-slate-800 disabled:opacity-40"
          >
            Read IR Sensors (i)
          </button>
          <button
            type="button"
            disabled={!isReady}
            onClick={() => send(':BEEP')}
            className={cn(
              'flex items-center justify-center gap-1.5 rounded border px-2.5 py-1.5 text-xs font-medium disabled:opacity-40',
              tel?.buzzer_active === 1
                ? 'border-amber-400 bg-amber-500/25 text-amber-100'
                : 'border-cyan-500/40 bg-cyan-500/15 text-cyan-200 hover:bg-cyan-500/25',
            )}
            title="Trigger 450ms test beep on PC1 (Arduino A4) buzzer (:BEEP)"
          >
            <Volume2 className={cn('h-3.5 w-3.5', tel?.buzzer_active === 1 && 'animate-pulse text-amber-300')} />
            {tel?.buzzer_active === 1 ? 'BEEPING' : 'Test Buzzer'}
          </button>
          <button
            type="button"
            disabled={!isReady}
            onClick={() => send(telemEnabled ? ':TELEM 0' : ':TELEM 1')}
            className={cn(
              'rounded border px-2.5 py-1.5 text-xs font-medium disabled:opacity-40',
              telemEnabled
                ? 'border-emerald-500/40 bg-emerald-500/15 text-emerald-200 hover:bg-emerald-500/25'
                : 'border-amber-500/40 bg-amber-500/15 text-amber-200 hover:bg-amber-500/25',
            )}
          >
            {telemEnabled ? 'Telemetry: ON' : 'Telemetry: OFF'}
          </button>
        </div>

        {/* Firmware Single-Key Fine Increments */}
        <div className="flex flex-wrap items-center gap-2 border-t border-slate-800/80 pt-2.5 text-xs">
          <span className="font-mono text-[10px] text-slate-400 uppercase">Step Nudges:</span>
          {[
            { cmd: '+', label: 'Base +5 (+)' },
            { cmd: '-', label: 'Base -5 (-)' },
            { cmd: 'q', label: 'Kp +0.5 (q)' },
            { cmd: 'a', label: 'Kp -0.5 (a)' },
            { cmd: 'w', label: 'Kd +1 (w)' },
            { cmd: 's', label: 'Kd -1 (s)' },
          ].map((b) => (
            <button
              key={b.cmd}
              type="button"
              disabled={!isReady}
              onClick={() => send(b.cmd)}
              className="rounded border border-slate-700/80 bg-slate-900 px-2 py-1 font-mono text-[11px] text-slate-200 hover:bg-slate-800 disabled:opacity-40"
            >
              {b.label}
            </button>
          ))}
        </div>
      </div>
    </Panel>
  );
}
