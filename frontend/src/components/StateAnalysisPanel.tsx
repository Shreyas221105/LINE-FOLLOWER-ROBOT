import { Activity, AlertTriangle, Radar } from 'lucide-react';
import { cn, fmtNum, fmtTime, getRobotStateStyle } from '../lib/utils';
import { robotStore, useRobotSnapshot } from '../store/robotStore';
import { Panel, StatusPill } from './ui/Panel';

export function StateAnalysisPanel() {
  const snap = useRobotSnapshot();
  const tel = snap?.telemetry;
  const der = snap?.derived;
  const timeline = robotStore.stateTimeline;

  return (
    <Panel
      title="Robot State & Movement Analysis"
      subtitle="Firmware state + oscillation & recovery diagnostics"
      badge={
        der?.oscillation_detected ? (
          <StatusPill tone="amber" pulse>
            OSCILLATION DETECTED
          </StatusPill>
        ) : (
          <StatusPill tone="emerald">STABLE</StatusPill>
        )
      }
    >
      <div className="flex flex-col gap-3">
        {/* Current state & movement diagnostics */}
        <div className="grid grid-cols-2 gap-2 sm:grid-cols-4">
          <div className="rounded border border-slate-800/80 bg-[#0b111c] p-2">
            <div className="text-[10px] text-slate-400 uppercase">Operating State</div>
            <div className="mt-1">
              <span
                className={cn(
                  'inline-block rounded border px-2 py-0.5 font-mono text-xs font-semibold',
                  getRobotStateStyle(tel?.robot_state ?? null),
                )}
              >
                {tel?.robot_state ?? 'UNKNOWN'}
              </span>
            </div>
          </div>

          <div className="rounded border border-slate-800/80 bg-[#0b111c] p-2">
            <div className="text-[10px] text-slate-400 uppercase">Firmware Mode</div>
            <div className="mt-1 font-mono text-xs font-semibold text-cyan-300">
              {tel?.mode ?? '—'}
            </div>
          </div>

          <div className="rounded border border-slate-800/80 bg-[#0b111c] p-2">
            <div className="text-[10px] text-slate-400 uppercase">Error Crossings (2s)</div>
            <div className="mt-1 flex items-center gap-1.5 font-mono text-xs font-semibold">
              <Activity className="h-3.5 w-3.5 text-amber-300" />
              <span className={der?.oscillation_detected ? 'text-amber-300' : 'text-slate-200'}>
                {der?.error_zero_crossings_2s ?? 0}
              </span>
            </div>
          </div>

          <div className="rounded border border-slate-800/80 bg-[#0b111c] p-2">
            <div className="text-[10px] text-slate-400 uppercase">Ultrasonic (A3/A2)</div>
            <div className="mt-1 flex items-center gap-1.5 font-mono text-xs font-semibold">
              <Radar
                className={cn(
                  'h-3.5 w-3.5',
                  tel?.obstacle_detected === 1
                    ? 'animate-pulse text-red-400'
                    : tel?.ultra_ok === 1
                      ? 'text-emerald-400'
                      : 'text-slate-500',
                )}
              />
              <span
                className={
                  tel?.obstacle_detected === 1
                    ? 'text-red-300'
                    : tel?.ultra_ok === 1
                      ? 'text-emerald-300'
                      : 'text-slate-400'
                }
              >
                {tel?.ultra_ok === 1 && tel.obstacle_cm !== null
                  ? `${fmtNum(tel.obstacle_cm, 1, ' cm')}${tel.obstacle_detected === 1 ? ' BLOCKED' : ''}`
                  : 'No echo'}
              </span>
            </div>
          </div>
        </div>

        {/* Obstacle & Behavioral warnings */}
        {tel?.obstacle_detected === 1 && (
          <div className="flex items-center gap-2 rounded border border-red-500/50 bg-red-950/45 px-3 py-2 text-xs text-red-200">
            <AlertTriangle className="h-4 w-4 shrink-0 text-red-400" />
            <span>
              <strong>OBSTACLE DETECTED</strong> at {fmtNum(tel.obstacle_cm, 1, ' cm')} — forward motion paused (Reverse still allowed).
            </span>
          </div>
        )}

        {der?.oscillation_detected && (
          <div className="flex items-center gap-2 rounded border border-amber-500/40 bg-amber-950/35 px-3 py-2 text-xs text-amber-200">
            <AlertTriangle className="h-4 w-4 shrink-0 text-amber-400" />
            <span>
              Rapid error sign reversals ({der.error_zero_crossings_2s} in 2s). Consider lowering Kp or increasing Kd.
            </span>
          </div>
        )}

        {/* Activity Timeline */}
        <div className="rounded-md border border-slate-800/80 bg-[#0b111c]">
          <div className="border-b border-slate-800/80 px-3 py-1.5 text-[10px] font-semibold tracking-wider text-slate-400 uppercase">
            Live State Transition Timeline
          </div>
          <div className="max-h-44 overflow-y-auto divide-y divide-slate-800/50">
            {timeline.length === 0 ? (
              <div className="px-3 py-4 text-center font-mono text-xs text-slate-500">
                No state transitions recorded yet.
              </div>
            ) : (
              [...timeline]
                .reverse()
                .slice(0, 20)
                .map((entry, idx) => (
                  <div
                    key={`${entry.wall_ms}-${idx}`}
                    className="flex items-center justify-between gap-2 px-3 py-1.5 text-xs"
                  >
                    <div className="flex items-center gap-2">
                      <span className="font-mono text-[11px] text-slate-500 tabular-nums">
                        {fmtTime(entry.wall_ms)}
                      </span>
                      <span
                        className={cn(
                          'rounded border px-1.5 py-0.5 font-mono text-[10px] font-semibold',
                          getRobotStateStyle(entry.state),
                        )}
                      >
                        {entry.state}
                      </span>
                    </div>
                    <span className="font-mono text-[10px] text-slate-400 tabular-nums">
                      {entry.duration_ms !== null ? `${(entry.duration_ms / 1000).toFixed(2)}s` : 'ACTIVE'}
                    </span>
                  </div>
                ))
            )}
          </div>
        </div>
      </div>
    </Panel>
  );
}
