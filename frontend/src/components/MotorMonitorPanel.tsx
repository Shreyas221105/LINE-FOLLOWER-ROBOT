import { ArrowDown, ArrowUp, Minus } from 'lucide-react';
import { cn, fmtInt, fmtNum } from '../lib/utils';
import { useChartsPaused, useRobotSnapshot } from '../store/robotStore';
import type { MotorDir } from '../types/robot';
import { TimeSeriesChart } from './TimeSeriesChart';
import { Panel, StatusPill } from './ui/Panel';

function MotorCard({
  side,
  pins,
  dir,
  reqPct,
  actualPwm,
  encCount,
  rpm,
  speedMmS,
  distMm,
  saturated,
  accent,
}: {
  side: 'LEFT' | 'RIGHT';
  pins: string;
  dir: MotorDir;
  reqPct: number | null | undefined;
  actualPwm: number | null | undefined;
  encCount: number | null | undefined;
  rpm: number | null | undefined;
  speedMmS: number | null | undefined;
  distMm: number | null | undefined;
  saturated: boolean;
  accent: 'emerald' | 'sky';
}) {
  const barWidth = actualPwm !== null && actualPwm !== undefined ? Math.min(100, Math.abs(actualPwm)) : 0;
  const reqWidth = reqPct !== null && reqPct !== undefined ? Math.min(100, Math.abs(reqPct)) : 0;

  return (
    <div className="flex flex-col gap-2.5 rounded-md border border-slate-800/90 bg-[#0b111c] p-3">
      <div className="flex items-center justify-between gap-2">
        <div>
          <div className="flex items-center gap-2">
            <span className={cn('text-xs font-bold tracking-wide', accent === 'emerald' ? 'text-emerald-300' : 'text-sky-300')}>
              {side} MOTOR
            </span>
            {saturated && (
              <span className="rounded border border-red-500/50 bg-red-500/15 px-1.5 py-0.5 font-mono text-[9px] font-bold text-red-300">
                SATURATED
              </span>
            )}
          </div>
          <div className="font-mono text-[10px] text-slate-500">{pins}</div>
        </div>

        <span
          className={cn(
            'inline-flex items-center gap-1 rounded border px-2 py-0.5 font-mono text-[11px] font-semibold',
            dir === 'FORWARD'
              ? 'border-emerald-500/40 bg-emerald-500/15 text-emerald-300'
              : dir === 'REVERSE'
                ? 'border-amber-500/40 bg-amber-500/15 text-amber-300'
                : 'border-slate-700 bg-slate-800/70 text-slate-400',
          )}
        >
          {dir === 'FORWARD' ? <ArrowUp className="h-3 w-3" /> : dir === 'REVERSE' ? <ArrowDown className="h-3 w-3" /> : <Minus className="h-3 w-3" />}
          {dir ?? '—'}
        </span>
      </div>

      {/* Requested vs Actual PWM visual bars */}
      <div className="space-y-1.5">
        <div className="flex items-center justify-between font-mono text-[11px]">
          <span className="text-slate-400">Requested Cmd</span>
          <span className="text-slate-200 tabular-nums">{fmtNum(reqPct, 1, '%')}</span>
        </div>
        <div className="h-1.5 w-full overflow-hidden rounded-full bg-slate-900">
          <div
            className="h-full rounded-full bg-slate-400 transition-all duration-75"
            style={{ width: `${reqWidth}%` }}
          />
        </div>

        <div className="flex items-center justify-between font-mono text-[11px]">
          <span className="text-slate-400">Applied PWM (min-mapped)</span>
          <span className={cn('font-semibold tabular-nums', accent === 'emerald' ? 'text-emerald-300' : 'text-sky-300')}>
            {fmtNum(actualPwm, 1, '%')}
          </span>
        </div>
        <div className="h-2 w-full overflow-hidden rounded-full bg-slate-900">
          <div
            className={cn(
              'h-full rounded-full transition-all duration-75',
              dir === 'REVERSE' ? 'bg-amber-400' : accent === 'emerald' ? 'bg-emerald-400' : 'bg-sky-400',
            )}
            style={{ width: `${barWidth}%` }}
          />
        </div>
      </div>

      <div className="grid grid-cols-2 gap-2 pt-0.5">
        <div className="rounded border border-slate-800/80 bg-[#080d16] px-2 py-1">
          <div className="text-[10px] text-slate-400">Encoder Ticks</div>
          <div className="font-mono text-xs font-semibold text-slate-100 tabular-nums">
            {fmtInt(encCount)}
          </div>
        </div>
        <div className="rounded border border-slate-800/80 bg-[#080d16] px-2 py-1">
          <div className="text-[10px] text-slate-400">Est. Wheel RPM</div>
          <div className="font-mono text-xs font-semibold text-amber-300 tabular-nums">
            {fmtNum(rpm, 1)}
          </div>
        </div>
        <div className="rounded border border-slate-800/80 bg-[#080d16] px-2 py-1">
          <div className="text-[10px] text-slate-400">Linear Speed</div>
          <div className="font-mono text-xs text-slate-200 tabular-nums">
            {fmtNum(speedMmS, 0, ' mm/s')}
          </div>
        </div>
        <div className="rounded border border-slate-800/80 bg-[#080d16] px-2 py-1">
          <div className="text-[10px] text-slate-400">Wheel Distance</div>
          <div className="font-mono text-xs text-slate-200 tabular-nums">
            {fmtNum(distMm, 0, ' mm')}
          </div>
        </div>
      </div>
    </div>
  );
}

export function MotorMonitorPanel() {
  const snap = useRobotSnapshot();
  const paused = useChartsPaused();
  const tel = snap?.telemetry;
  const der = snap?.derived;

  const syncTone =
    der?.wheel_sync_status === 'SYNCHRONIZED'
      ? 'emerald'
      : der?.wheel_sync_status === 'STALL_SUSPECTED'
        ? 'red'
        : der?.wheel_sync_status === 'ASYMMETRIC_DRIFT'
          ? 'amber'
          : der?.wheel_sync_status === 'DIFFERENTIAL_TURN'
            ? 'cyan'
            : 'slate';

  return (
    <Panel
      title="Wheel, Motor & Encoder Coordination"
      subtitle="L298N H-Bridge + 20 PPR Single-Channel Encoders"
      badge={<StatusPill tone={syncTone}>{der?.wheel_sync_status ?? 'UNKNOWN'}</StatusPill>}
    >
      <div className="flex flex-col gap-3">
        <div className="grid grid-cols-1 gap-3 md:grid-cols-2">
          <MotorCard
            side="LEFT"
            pins="IN1 PA6 • IN2 PA5 • ENA PA7 (TIM3_CH2) • ENC PB9"
            dir={tel?.left_dir ?? null}
            reqPct={tel?.left_req}
            actualPwm={tel?.left_pwm}
            encCount={tel?.left_enc}
            rpm={der?.left_rpm}
            speedMmS={der?.left_speed_mm_s}
            distMm={der?.left_dist_mm}
            saturated={tel?.sat_l === 1}
            accent="emerald"
          />
          <MotorCard
            side="RIGHT"
            pins="IN3 PA0 • IN4 PA1 • ENB PB10 (TIM2_CH3) • ENC PB8"
            dir={tel?.right_dir ?? null}
            reqPct={tel?.right_req}
            actualPwm={tel?.right_pwm}
            encCount={tel?.right_enc}
            rpm={der?.right_rpm}
            speedMmS={der?.right_speed_mm_s}
            distMm={der?.right_dist_mm}
            saturated={tel?.sat_r === 1}
            accent="sky"
          />
        </div>

        {/* Wheel Coordination Summary Bar */}
        <div className="rounded-md border border-slate-800/80 bg-[#0b111c] p-2.5">
          <div className="mb-2 flex flex-wrap items-center justify-between gap-2 text-[11px]">
            <span className="font-semibold text-slate-300">Wheel Coordination Indicator</span>
            <span className="font-mono text-[10px] text-slate-400">
              Note: Equal PWM does not guarantee equal RPM (load/friction/battery dependent)
            </span>
          </div>
          <div className="grid grid-cols-2 gap-2 sm:grid-cols-5">
            <div className="rounded border border-slate-800/70 bg-[#080d16] px-2 py-1">
              <div className="text-[10px] text-slate-400">PWM Δ (L−R)</div>
              <div className="font-mono text-xs font-semibold text-slate-100 tabular-nums">
                {fmtNum(der?.pwm_diff_pct, 1, '%')}
              </div>
            </div>
            <div className="rounded border border-slate-800/70 bg-[#080d16] px-2 py-1">
              <div className="text-[10px] text-slate-400">RPM Δ (L−R)</div>
              <div className="font-mono text-xs font-semibold text-amber-300 tabular-nums">
                {fmtNum(der?.rpm_diff, 1)}
              </div>
            </div>
            <div className="rounded border border-slate-800/70 bg-[#080d16] px-2 py-1">
              <div className="text-[10px] text-slate-400">Left RPM</div>
              <div className="font-mono text-xs font-semibold text-emerald-300 tabular-nums">
                {fmtNum(der?.left_rpm, 1)}
              </div>
            </div>
            <div className="rounded border border-slate-800/70 bg-[#080d16] px-2 py-1">
              <div className="text-[10px] text-slate-400">Right RPM</div>
              <div className="font-mono text-xs font-semibold text-sky-300 tabular-nums">
                {fmtNum(der?.right_rpm, 1)}
              </div>
            </div>
            <div className="rounded border border-slate-800/70 bg-[#080d16] px-2 py-1">
              <div className="text-[10px] text-slate-400">Sync State</div>
              <div className="font-mono text-[11px] font-semibold text-cyan-300">
                {der?.wheel_sync_status ?? 'UNKNOWN'}
              </div>
            </div>
          </div>
        </div>

        {/* Live Wheel Comparison Chart */}
        <TimeSeriesChart
          title="Left vs Right Applied PWM % & Wheel RPM"
          subtitle="Live 30s comparison"
          height={155}
          windowSec={30}
          paused={paused}
          compact
          series={[
            { key: 'left_pwm', label: 'L PWM %', color: '#34d399', value: (s) => s.left_pwm },
            { key: 'right_pwm', label: 'R PWM %', color: '#38bdf8', value: (s) => s.right_pwm },
            { key: 'left_rpm', label: 'L RPM', color: '#fbbf24', dash: [4, 3], value: (s) => s.left_rpm },
            { key: 'right_rpm', label: 'R RPM', color: '#a78bfa', dash: [4, 3], value: (s) => s.right_rpm },
          ]}
        />
      </div>
    </Panel>
  );
}
