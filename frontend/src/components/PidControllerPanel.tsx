import { useEffect, useState } from 'react';
import { ArrowRight, CheckCircle2, Clock, AlertTriangle } from 'lucide-react';
import { cn, fmtNum } from '../lib/utils';
import { robotStore, useChartsPaused, useRobotSnapshot } from '../store/robotStore';
import { TimeSeriesChart } from './TimeSeriesChart';
import { Panel, StatusPill } from './ui/Panel';

function SignedBar({ value, maxAbs, color }: { value: number | null | undefined; maxAbs: number; color: string }) {
  const v = value ?? 0;
  const pct = Math.min(50, (Math.abs(v) / Math.max(1, maxAbs)) * 50);
  const left = v >= 0 ? 50 : 50 - pct;
  return (
    <div className="relative h-2 w-full overflow-hidden rounded-full bg-slate-900 ring-1 ring-slate-800">
      <div className="absolute top-0 bottom-0 left-1/2 w-px bg-slate-600" />
      <div
        className="absolute top-0 bottom-0 rounded-full transition-all duration-75"
        style={{ left: `${left}%`, width: `${pct}%`, backgroundColor: color }}
      />
    </div>
  );
}

export function PidControllerPanel() {
  const snap = useRobotSnapshot();
  const paused = useChartsPaused();
  const tel = snap?.telemetry;
  const params = snap?.params;

  const confirmedKp = params?.confirmed?.kp ?? tel?.kp ?? null;
  const confirmedKd = params?.confirmed?.kd ?? tel?.kd ?? null;
  const confirmedMin = params?.confirmed?.motor_min_pct ?? 45;
  const confirmedMax = params?.confirmed?.motor_max_pct ?? 100;
  const pendingKp = params?.pending?.kp;
  const pendingKd = params?.pending?.kd;

  const [kpInput, setKpInput] = useState<string>('6.0');
  const [kdInput, setKdInput] = useState<string>('15.0');
  const [kpDirty, setKpDirty] = useState(false);
  const [kdDirty, setKdDirty] = useState(false);
  const [tuneErr, setTuneErr] = useState<string | null>(null);

  useEffect(() => {
    if (!kpDirty && confirmedKp !== null) {
      setKpInput(confirmedKp.toFixed(2));
    }
  }, [confirmedKp, kpDirty]);

  useEffect(() => {
    if (!kdDirty && confirmedKd !== null) {
      setKdInput(confirmedKd.toFixed(2));
    }
  }, [confirmedKd, kdDirty]);

  const applyGain = async (key: 'kp' | 'kd', rawVal: string, min: number, max: number) => {
    const parsed = Number(rawVal);
    if (!Number.isFinite(parsed) || parsed < min || parsed > max) {
      setTuneErr(`${key.toUpperCase()} must be between ${min} and ${max}`);
      return;
    }
    setTuneErr(null);
    if (key === 'kp') setKpDirty(false);
    else setKdDirty(false);
    try {
      await robotStore.sendParams({ [key]: Number(parsed.toFixed(2)) });
    } catch (err) {
      setTuneErr(err instanceof Error ? err.message : 'Failed to send gain');
    }
  };

  const isConn = snap?.source_mode === 'simulator' || snap?.connection.state === 'CONNECTED';
  const saturated = tel?.sat_l === 1 || tel?.sat_r === 1;
  const activeFlow = isConn && tel?.running === 1 && tel?.arming === 0;

  return (
    <Panel
      title="PD Controller Internals & Live Tuning"
      subtitle="STM32 200 Hz (5 ms) loop — browser never runs control loop"
      badge={
        saturated ? (
          <StatusPill tone="red" pulse>
            OUTPUT SATURATED
          </StatusPill>
        ) : activeFlow ? (
          <StatusPill tone="emerald" pulse>
            ACTIVE LOOP
          </StatusPill>
        ) : (
          <StatusPill tone="slate">STANDBY</StatusPill>
        )
      }
    >
      <div className="flex flex-col gap-3">
        {/* Exact Firmware Law Banner */}
        <div className="flex flex-wrap items-center justify-between gap-2 rounded-md border border-cyan-500/25 bg-cyan-950/20 px-3 py-2">
          <div className="font-mono text-xs text-cyan-200">
            <span className="text-slate-400">Firmware PD Law: </span>
            <strong>correction = Kp × error + Kd × (error − previousError)</strong>
          </div>
          <span className="font-mono text-[10px] text-cyan-300/80">
            Δt not divided (per 5 ms tick) • Left = Base + corr • Right = Base − corr
          </span>
        </div>

        {/* Animated 4-Stage Signal Flow Pipeline */}
        <div className="grid grid-cols-1 items-stretch gap-2 lg:grid-cols-11">
          {/* Stage 1: Error */}
          <div className="flex flex-col justify-between rounded-md border border-slate-800 bg-[#0b111c] p-2.5 lg:col-span-2">
            <div className="text-[10px] font-semibold tracking-wider text-slate-400 uppercase">
              1. Sensor Error
            </div>
            <div className="my-1.5 space-y-1 font-mono text-xs">
              <div className="flex justify-between">
                <span className="text-slate-400">error</span>
                <span className="font-bold text-cyan-300 tabular-nums">{fmtNum(tel?.error, 2)}</span>
              </div>
              <div className="flex justify-between">
                <span className="text-slate-400">prev</span>
                <span className="text-slate-300 tabular-nums">{fmtNum(tel?.previous_error, 2)}</span>
              </div>
              <div className="flex justify-between">
                <span className="text-slate-400">Δerr</span>
                <span className="text-amber-300 tabular-nums">{fmtNum(tel?.delta_error, 2)}</span>
              </div>
            </div>
            <SignedBar value={tel?.error} maxAbs={7} color="#22d3ee" />
          </div>

          <div className="hidden items-center justify-center lg:flex">
            <ArrowRight className={cn('h-4 w-4', activeFlow ? 'animate-pulse text-cyan-400' : 'text-slate-600')} />
          </div>

          {/* Stage 2: P + D Terms */}
          <div className="flex flex-col justify-between rounded-md border border-slate-800 bg-[#0b111c] p-2.5 lg:col-span-3">
            <div className="text-[10px] font-semibold tracking-wider text-slate-400 uppercase">
              2. P + D Contributions
            </div>
            <div className="my-1.5 space-y-2 font-mono text-xs">
              <div>
                <div className="mb-0.5 flex justify-between">
                  <span className="text-sky-300">P = Kp × err</span>
                  <span className="font-bold text-sky-300 tabular-nums">{fmtNum(tel?.p_term, 2)}</span>
                </div>
                <SignedBar value={tel?.p_term} maxAbs={100} color="#38bdf8" />
              </div>
              <div>
                <div className="mb-0.5 flex justify-between">
                  <span className="text-violet-300">D = Kd × Δerr</span>
                  <span className="font-bold text-violet-300 tabular-nums">{fmtNum(tel?.d_term, 2)}</span>
                </div>
                <SignedBar value={tel?.d_term} maxAbs={100} color="#a78bfa" />
              </div>
            </div>
          </div>

          <div className="hidden items-center justify-center lg:flex">
            <ArrowRight className={cn('h-4 w-4', activeFlow ? 'animate-pulse text-amber-400' : 'text-slate-600')} />
          </div>

          {/* Stage 3: Final Correction */}
          <div className="flex flex-col justify-between rounded-md border border-slate-800 bg-[#0b111c] p-2.5 lg:col-span-2">
            <div className="text-[10px] font-semibold tracking-wider text-slate-400 uppercase">
              3. Correction
            </div>
            <div className="my-1.5 space-y-1 font-mono text-xs">
              <div className="flex justify-between">
                <span className="text-slate-400">corr</span>
                <span className="text-sm font-bold text-amber-300 tabular-nums">
                  {fmtNum(tel?.correction, 2)}
                </span>
              </div>
              <div className="flex justify-between">
                <span className="text-slate-400">base</span>
                <span className="text-slate-200 tabular-nums">{fmtNum(tel?.base_speed, 1, '%')}</span>
              </div>
              <div className="flex justify-between">
                <span className="text-slate-400">limits</span>
                <span className="text-[10px] text-slate-300 tabular-nums">
                  {confirmedMin}..{confirmedMax}%
                </span>
              </div>
            </div>
            <SignedBar value={tel?.correction} maxAbs={100} color="#fbbf24" />
          </div>

          <div className="hidden items-center justify-center lg:flex">
            <ArrowRight className={cn('h-4 w-4', activeFlow ? 'animate-pulse text-emerald-400' : 'text-slate-600')} />
          </div>

          {/* Stage 4: Motor Commands */}
          <div className="flex flex-col justify-between rounded-md border border-slate-800 bg-[#0b111c] p-2.5 lg:col-span-2">
            <div className="text-[10px] font-semibold tracking-wider text-slate-400 uppercase">
              4. Motor Output
            </div>
            <div className="my-1.5 space-y-1.5 font-mono text-xs">
              <div className="flex items-center justify-between">
                <span className="text-emerald-300">L req / pwm</span>
                <span className="tabular-nums text-emerald-200">
                  {fmtNum(tel?.left_req, 0)} / <strong>{fmtNum(tel?.left_pwm, 1)}%</strong>
                </span>
              </div>
              <div className="flex items-center justify-between">
                <span className="text-sky-300">R req / pwm</span>
                <span className="tabular-nums text-sky-200">
                  {fmtNum(tel?.right_req, 0)} / <strong>{fmtNum(tel?.right_pwm, 1)}%</strong>
                </span>
              </div>
              <div className="flex justify-between text-[10px]">
                <span className="text-slate-400">saturation</span>
                <span className={saturated ? 'font-bold text-red-300' : 'text-slate-400'}>
                  L:{tel?.sat_l ?? '—'} R:{tel?.sat_r ?? '—'}
                </span>
              </div>
            </div>
          </div>
        </div>

        {/* Interactive Kp & Kd Tuning with Confirmed vs Pending Verification */}
        <div className="grid grid-cols-1 gap-3 md:grid-cols-2">
          {/* Kp Control */}
          <div className="rounded-md border border-slate-800/80 bg-[#0b111c] p-3">
            <div className="mb-2 flex items-center justify-between gap-2">
              <div>
                <span className="text-xs font-semibold text-slate-200">Kp (Proportional Gain)</span>
                <span className="ml-2 font-mono text-[10px] text-slate-400">range 0.0 – 50.0</span>
              </div>
              <GainStatusBadge confirmed={confirmedKp} pending={pendingKp} />
            </div>

            <div className="flex items-center gap-2.5">
              <input
                type="range"
                min={0}
                max={50}
                step={0.25}
                value={Number(kpInput) || 0}
                onChange={(e) => {
                  setKpDirty(true);
                  setKpInput(e.target.value);
                }}
                className="h-1.5 flex-1 cursor-pointer accent-cyan-400"
              />
              <input
                type="number"
                min={0}
                max={50}
                step={0.25}
                value={kpInput}
                onChange={(e) => {
                  setKpDirty(true);
                  setKpInput(e.target.value);
                }}
                className="w-20 rounded border border-slate-700 bg-slate-900 px-2 py-1 font-mono text-xs text-slate-100 tabular-nums focus:border-cyan-400 focus:outline-none"
              />
              <button
                type="button"
                onClick={() => void applyGain('kp', kpInput, 0, 50)}
                className="rounded border border-cyan-500/40 bg-cyan-500/20 px-2.5 py-1 text-xs font-semibold text-cyan-200 hover:bg-cyan-500/30"
              >
                Apply
              </button>
            </div>
          </div>

          {/* Kd Control */}
          <div className="rounded-md border border-slate-800/80 bg-[#0b111c] p-3">
            <div className="mb-2 flex items-center justify-between gap-2">
              <div>
                <span className="text-xs font-semibold text-slate-200">Kd (Derivative Gain)</span>
                <span className="ml-2 font-mono text-[10px] text-slate-400">range 0.0 – 100.0</span>
              </div>
              <GainStatusBadge confirmed={confirmedKd} pending={pendingKd} />
            </div>

            <div className="flex items-center gap-2.5">
              <input
                type="range"
                min={0}
                max={100}
                step={0.5}
                value={Number(kdInput) || 0}
                onChange={(e) => {
                  setKdDirty(true);
                  setKdInput(e.target.value);
                }}
                className="h-1.5 flex-1 cursor-pointer accent-violet-400"
              />
              <input
                type="number"
                min={0}
                max={100}
                step={0.5}
                value={kdInput}
                onChange={(e) => {
                  setKdDirty(true);
                  setKdInput(e.target.value);
                }}
                className="w-20 rounded border border-slate-700 bg-slate-900 px-2 py-1 font-mono text-xs text-slate-100 tabular-nums focus:border-violet-400 focus:outline-none"
              />
              <button
                type="button"
                onClick={() => void applyGain('kd', kdInput, 0, 100)}
                className="rounded border border-violet-500/40 bg-violet-500/20 px-2.5 py-1 text-xs font-semibold text-violet-200 hover:bg-violet-500/30"
              >
                Apply
              </button>
            </div>
          </div>
        </div>

        {tuneErr && (
          <div className="rounded border border-red-500/40 bg-red-950/40 px-2.5 py-1 font-mono text-[11px] text-red-200">
            {tuneErr}
          </div>
        )}

        {/* Live PID Error & P/D/Correction Graph */}
        <div className="grid grid-cols-1 gap-3 lg:grid-cols-2">
          <TimeSeriesChart
            title="Error vs Time"
            subtitle="Weighted IR position (-7..+7)"
            height={150}
            windowSec={30}
            paused={paused}
            compact
            series={[
              { key: 'err', label: 'Error', color: '#22d3ee', value: (s) => s.error },
              { key: 'prev_err', label: 'Prev Error', color: '#64748b', dash: [3, 3], value: (s) => s.previous_error },
              { key: 'd_err', label: 'ΔError', color: '#fbbf24', value: (s) => s.delta_error },
            ]}
          />
          <TimeSeriesChart
            title="P, D & Final Correction vs Time"
            subtitle="Controller output contributions"
            height={150}
            windowSec={30}
            paused={paused}
            compact
            series={[
              { key: 'p_term', label: 'P Term', color: '#38bdf8', value: (s) => s.p_term },
              { key: 'd_term', label: 'D Term', color: '#a78bfa', value: (s) => s.d_term },
              { key: 'corr', label: 'Correction', color: '#fbbf24', width: 2, value: (s) => s.correction },
            ]}
          />
        </div>
      </div>
    </Panel>
  );
}

function GainStatusBadge({
  confirmed,
  pending,
}: {
  confirmed: number | null;
  pending?: { requested: number; status: string };
}) {
  if (pending?.status === 'pending') {
    return (
      <span className="inline-flex items-center gap-1 font-mono text-[10px] text-amber-300">
        <Clock className="h-3 w-3 animate-spin" />
        Pending {pending.requested} (STM32: {confirmed !== null ? confirmed.toFixed(2) : '—'})
      </span>
    );
  }
  if (pending?.status === 'timeout' || pending?.status === 'rejected') {
    return (
      <span className="inline-flex items-center gap-1 font-mono text-[10px] text-red-300">
        <AlertTriangle className="h-3 w-3" />
        {pending.status.toUpperCase()} (STM32: {confirmed !== null ? confirmed.toFixed(2) : '—'})
      </span>
    );
  }
  return (
    <span className="inline-flex items-center gap-1 font-mono text-[10px] text-emerald-300">
      <CheckCircle2 className="h-3 w-3" />
      STM32: {confirmed !== null ? confirmed.toFixed(2) : 'unconfirmed'}
    </span>
  );
}
