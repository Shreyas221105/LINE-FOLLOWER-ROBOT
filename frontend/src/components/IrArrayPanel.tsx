import { cn, fmtNum } from '../lib/utils';
import { useRobotSnapshot } from '../store/robotStore';
import { Panel, StatusPill } from './ui/Panel';

const IR_PINS = ['PA10', 'PB3', 'PB5', 'PB4', 'PA8', 'PA9', 'PC7', 'PB6'];
const IR_WEIGHTS = [-7, -5, -3, -1, 1, 3, 5, 7];

export function IrArrayPanel() {
  const snap = useRobotSnapshot();
  const tel = snap?.telemetry;
  const der = snap?.derived;

  const isConn = snap?.source_mode === 'simulator' || snap?.connection.state === 'CONNECTED';
  const sensors = isConn ? tel?.sensors : null;
  const count = isConn ? tel?.sensor_count : null;
  const err = isConn ? tel?.error : null;

  const patternStr = sensors ? sensors.join(' ') : '? ? ? ? ? ? ? ?';
  const activeIndices = sensors
    ? sensors.map((v, i) => (v === 1 ? i + 1 : null)).filter((x): x is number => x !== null)
    : null;
  const activeLightsLabel =
    activeIndices === null
      ? 'UNKNOWN'
      : activeIndices.length === 0
        ? 'NONE (0/8)'
        : activeIndices.map((n) => `#${n}`).join(', ');
  const lineLost = count === 0;
  const allBlack = count === 8;
  const centered = der?.line_centered === true;

  // Map error (-7..+7) to 0..100% slider track position
  const markerPct =
    err !== null && err !== undefined && !lineLost
      ? Math.max(0, Math.min(100, ((err + 7) / 14) * 100))
      : null;

  return (
    <Panel
      title="8-Channel IR Sensor Array (RLS08)"
      subtitle="BLACK_IS_HIGH = 1 • Physical L→R order"
      badge={
        !sensors ? (
          <StatusPill tone="slate">NO SENSOR DATA</StatusPill>
        ) : lineLost ? (
          <StatusPill tone="red" pulse>
            LINE LOST (0/8)
          </StatusPill>
        ) : allBlack ? (
          <StatusPill tone="amber">INTERSECTION / ALL BLACK (8/8)</StatusPill>
        ) : centered ? (
          <StatusPill tone="emerald">LINE CENTERED</StatusPill>
        ) : (
          <StatusPill tone="cyan">
            {(err ?? 0) < 0 ? 'LINE LEFT' : 'LINE RIGHT'}
          </StatusPill>
        )
      }
      actions={
        <div className="flex flex-wrap items-center gap-2">
          <span
            className={cn(
              'rounded border px-2 py-0.5 font-mono text-xs font-semibold',
              activeIndices === null
                ? 'border-slate-700 bg-slate-900 text-slate-400'
                : activeIndices.length === 0
                  ? 'border-red-500/45 bg-red-500/15 text-red-300'
                  : 'border-emerald-500/45 bg-emerald-500/15 text-emerald-300',
            )}
          >
            ON: {activeLightsLabel}
          </span>
          <span className="rounded border border-slate-700/80 bg-slate-900 px-2 py-0.5 font-mono text-xs text-slate-200">
            {patternStr}
          </span>
        </div>
      }
    >
      <div className="flex flex-col gap-3">
        {/* Live 1..8 Light Status Strip */}
        <div className="flex flex-wrap items-center justify-between gap-2 rounded-md border border-slate-800/80 bg-[#0b111c] px-3 py-2">
          <div className="flex items-center gap-2 text-xs">
            <span className="font-semibold text-slate-300">Active Lights (1–8):</span>
            <span
              className={cn(
                'font-mono font-bold',
                activeIndices === null
                  ? 'text-slate-500'
                  : activeIndices.length === 0
                    ? 'text-red-300'
                    : 'text-emerald-300',
              )}
            >
              {activeLightsLabel}
            </span>
          </div>
          <div className="flex items-center gap-1.5">
            {[1, 2, 3, 4, 5, 6, 7, 8].map((num, idx) => {
              const on = sensors ? sensors[idx] === 1 : null;
              return (
                <div
                  key={num}
                  title={`Sensor ${num} (${IR_PINS[idx]}): ${on === null ? 'Unknown' : on ? 'ON / Black' : 'OFF / White'}`}
                  className={cn(
                    'flex h-6 w-6 items-center justify-center rounded-full border font-mono text-[11px] font-bold transition-all duration-75',
                    on === null
                      ? 'border-slate-700 bg-slate-900 text-slate-500'
                      : on
                        ? 'border-emerald-300 bg-emerald-400 text-slate-950 shadow-[0_0_10px_rgba(52,211,153,0.75)]'
                        : 'border-slate-700 bg-slate-900/90 text-slate-500',
                  )}
                >
                  {num}
                </div>
              );
            })}
          </div>
        </div>

        {/* 8 Individual Sensor Cells */}
        <div className="grid grid-cols-8 gap-1.5">
          {IR_PINS.map((pin, idx) => {
            const val = sensors ? sensors[idx] : null;
            const isBlack = val === 1;
            const isWhite = val === 0;
            return (
              <div
                key={pin}
                className={cn(
                  'flex flex-col items-center rounded-md border px-1 py-2 transition-colors',
                  isBlack
                    ? 'border-emerald-400/75 bg-emerald-500/15 shadow-[0_0_12px_rgba(16,185,129,0.2)]'
                    : isWhite
                      ? 'border-slate-700/80 bg-[#0b111c]'
                      : 'border-slate-800 bg-slate-900/40 opacity-60',
                )}
              >
                <div className="flex items-center gap-1">
                  <span
                    className={cn(
                      'h-2 w-2 rounded-full',
                      isBlack
                        ? 'bg-emerald-400 shadow-[0_0_6px_rgba(52,211,153,0.9)]'
                        : isWhite
                          ? 'bg-slate-700'
                          : 'bg-slate-800',
                    )}
                  />
                  <span className="font-mono text-[11px] font-bold text-slate-200">{idx + 1}</span>
                </div>
                <span className="font-mono text-[9px] text-slate-400">{pin}</span>
                <div
                  className={cn(
                    'my-1.5 flex h-6 w-6 items-center justify-center rounded font-mono text-xs font-bold',
                    isBlack
                      ? 'bg-emerald-400 text-slate-950'
                      : isWhite
                        ? 'bg-slate-800 text-slate-400'
                        : 'border border-dashed border-slate-600 text-slate-500',
                  )}
                >
                  {val === null ? '?' : val}
                </div>
                <span className="font-mono text-[10px] text-slate-400">
                  w={IR_WEIGHTS[idx] > 0 ? `+${IR_WEIGHTS[idx]}` : IR_WEIGHTS[idx]}
                </span>
                <span
                  className={cn(
                    'mt-0.5 text-[9px] font-semibold uppercase',
                    isBlack ? 'text-emerald-300' : isWhite ? 'text-slate-500' : 'text-slate-600',
                  )}
                >
                  {isBlack ? 'ON (BLK)' : isWhite ? 'OFF' : 'Unkn'}
                </span>
              </div>
            );
          })}
        </div>

        {/* Continuous Weighted Line Position Bar */}
        <div className="rounded-md border border-slate-800/80 bg-[#0b111c] px-3 py-2.5">
          <div className="mb-1.5 flex items-center justify-between text-[11px]">
            <span className="font-mono text-slate-400">← Left (-7)</span>
            <span className="font-mono text-slate-200">
              Weighted Line Position:{' '}
              <strong className="text-cyan-300 tabular-nums">
                {lineLost ? 'LOST (holding lastErr)' : fmtNum(err, 2)}
              </strong>
            </span>
            <span className="font-mono text-slate-400">Right (+7) →</span>
          </div>

          <div className="relative h-5 rounded bg-slate-900 ring-1 ring-slate-800">
            {/* Center crosshair */}
            <div className="absolute top-0 bottom-0 left-1/2 w-px bg-slate-600" />
            {/* Tick marks for -7..+7 */}
            {IR_WEIGHTS.map((w) => (
              <div
                key={w}
                className="absolute top-1 bottom-1 w-px bg-slate-800"
                style={{ left: `${((w + 7) / 14) * 100}%` }}
              />
            ))}
            {markerPct !== null && (
              <div
                className="absolute top-0.5 bottom-0.5 w-3.5 -translate-x-1/2 rounded-sm border border-amber-200 bg-amber-400 shadow-[0_0_10px_rgba(251,191,36,0.7)] transition-all duration-75"
                style={{ left: `${markerPct}%` }}
              />
            )}
          </div>
        </div>

        {/* Metrics row */}
        <div className="grid grid-cols-3 gap-2">
          <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-1.5">
            <div className="text-[10px] text-slate-400 uppercase">Active Sensors</div>
            <div className="font-mono text-sm font-semibold text-slate-100 tabular-nums">
              {count !== null && count !== undefined ? `${count} / 8` : '—'}
            </div>
          </div>
          <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-1.5">
            <div className="text-[10px] text-slate-400 uppercase">Weighted Error</div>
            <div className="font-mono text-sm font-semibold text-cyan-300 tabular-nums">
              {fmtNum(err, 2)}
            </div>
          </div>
          <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-1.5">
            <div className="text-[10px] text-slate-400 uppercase">Line Status</div>
            <div className="font-mono text-xs font-semibold text-slate-200">
              {!sensors
                ? 'UNKNOWN'
                : lineLost
                  ? 'LOST'
                  : allBlack
                    ? 'ALL BLACK / CROSS'
                    : centered
                      ? 'CENTERED'
                      : 'TRACKING'}
            </div>
          </div>
        </div>
      </div>
    </Panel>
  );
}
