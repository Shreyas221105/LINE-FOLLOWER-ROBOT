import { useEffect, useState } from 'react';
import { AlertTriangle, CheckCircle2, Clock, RotateCcw, Send } from 'lucide-react';
import { cn } from '../lib/utils';
import { robotStore, useRobotSnapshot } from '../store/robotStore';
import type { ParamSpec } from '../types/robot';
import { Panel, StatusPill } from './ui/Panel';

export function ParameterControlPanel() {
  const snap = useRobotSnapshot();
  const specs = Object.values(robotStore.paramSpecs);
  const confirmed = snap?.params.confirmed ?? {};
  const pending = snap?.params.pending ?? {};

  const [drafts, setDrafts] = useState<Record<string, string>>({});
  const [dirty, setDirty] = useState<Record<string, boolean>>({});
  const [validationError, setValidationError] = useState<string | null>(null);

  useEffect(() => {
    setDrafts((prev) => {
      const next = { ...prev };
      for (const spec of specs) {
        if (!dirty[spec.key]) {
          const val = confirmed[spec.key];
          if (val !== null && val !== undefined) {
            next[spec.key] = spec.kind === 'float' ? String(Number(val.toFixed(2))) : String(Math.round(val));
          } else if (next[spec.key] === undefined) {
            next[spec.key] = String(spec.default);
          }
        }
      }
      return next;
    });
  }, [confirmed, specs.length, dirty]);

  const validateSingle = (spec: ParamSpec, raw: string): number | string => {
    const num = Number(raw);
    if (!Number.isFinite(num)) return `${spec.label}: must be a valid number`;
    if (num < spec.min_val || num > spec.max_val) {
      return `${spec.label}: ${num} outside firmware limits [${spec.min_val}, ${spec.max_val}]`;
    }
    if (spec.key === 'motor_min_pct') {
      const maxCur = Number(drafts['motor_max_pct'] ?? confirmed['motor_max_pct'] ?? 100);
      if (num >= maxCur) return `Minimum Motor PWM (${num}%) must be < Maximum Motor PWM (${maxCur}%)`;
    }
    if (spec.key === 'motor_max_pct') {
      const minCur = Number(drafts['motor_min_pct'] ?? confirmed['motor_min_pct'] ?? 45);
      if (num <= minCur) return `Maximum Motor PWM (${num}%) must be > Minimum Motor PWM (${minCur}%)`;
    }
    return num;
  };

  const applyOne = async (spec: ParamSpec) => {
    const raw = drafts[spec.key] ?? String(spec.default);
    const res = validateSingle(spec, raw);
    if (typeof res === 'string') {
      setValidationError(res);
      return;
    }
    setValidationError(null);
    setDirty((d) => ({ ...d, [spec.key]: false }));
    try {
      await robotStore.sendParams({ [spec.key]: res });
    } catch (err) {
      setValidationError(err instanceof Error ? err.message : 'Parameter send failed');
    }
  };

  const applyAllDirty = async () => {
    const payload: Record<string, number> = {};
    for (const spec of specs) {
      if (!dirty[spec.key]) continue;
      const res = validateSingle(spec, drafts[spec.key] ?? String(spec.default));
      if (typeof res === 'string') {
        setValidationError(res);
        return;
      }
      payload[spec.key] = res;
    }
    if (Object.keys(payload).length === 0) return;
    setValidationError(null);
    setDirty({});
    try {
      await robotStore.sendParams(payload);
    } catch (err) {
      setValidationError(err instanceof Error ? err.message : 'Bulk parameter update failed');
    }
  };

  const dirtyCount = Object.values(dirty).filter(Boolean).length;
  const pendingCount = Object.values(pending).filter((p) => p.status === 'pending').length;

  return (
    <Panel
      title="Parameter Control Centre"
      subtitle="Strict STM32 bounds • Confirmed firmware values only"
      badge={
        pendingCount > 0 ? (
          <StatusPill tone="amber" pulse>
            {pendingCount} PENDING ACK
          </StatusPill>
        ) : (
          <StatusPill tone="emerald">SYNCED</StatusPill>
        )
      }
      actions={
        <div className="flex items-center gap-2">
          {dirtyCount > 0 && (
            <button
              type="button"
              onClick={() => void applyAllDirty()}
              className="inline-flex items-center gap-1 rounded border border-cyan-500/45 bg-cyan-500/20 px-2.5 py-1 text-xs font-semibold text-cyan-200 hover:bg-cyan-500/30"
            >
              <Send className="h-3.5 w-3.5" />
              Apply Modified ({dirtyCount})
            </button>
          )}
          <button
            type="button"
            onClick={() => {
              setDirty({});
              void robotStore.sendCommand(':PARAMS').catch(() => {});
            }}
            className="rounded border border-slate-700 bg-slate-900 px-2.5 py-1 text-xs text-slate-200 hover:bg-slate-800"
          >
            Read From STM32
          </button>
          <button
            type="button"
            onClick={() => {
              setDirty({});
              setValidationError(null);
              void robotStore.resetParams().catch((e) => setValidationError(e.message));
            }}
            className="inline-flex items-center gap-1 rounded border border-amber-500/40 bg-amber-500/15 px-2.5 py-1 text-xs font-medium text-amber-200 hover:bg-amber-500/25"
          >
            <RotateCcw className="h-3.5 w-3.5" />
            Reset Firmware Defaults
          </button>
        </div>
      }
    >
      <div className="flex flex-col gap-3">
        {validationError && (
          <div className="flex items-center gap-2 rounded border border-red-500/40 bg-red-950/50 px-3 py-2 font-mono text-xs text-red-200">
            <AlertTriangle className="h-4 w-4 shrink-0 text-red-400" />
            <span>{validationError}</span>
          </div>
        )}

        <div className="grid grid-cols-1 gap-2.5 md:grid-cols-2 xl:grid-cols-3">
          {specs.map((spec) => {
            const conf = confirmed[spec.key];
            const pend = pending[spec.key];
            const rawVal = drafts[spec.key] ?? String(spec.default);
            const numVal = Number(rawVal);
            const isDirty = !!dirty[spec.key];

            return (
              <div
                key={spec.key}
                className={cn(
                  'flex flex-col justify-between gap-2 rounded-md border p-3',
                  pend?.status === 'pending'
                    ? 'border-amber-500/50 bg-amber-950/15'
                    : isDirty
                      ? 'border-cyan-500/45 bg-cyan-950/15'
                      : 'border-slate-800/85 bg-[#0b111c]',
                )}
              >
                <div>
                  <div className="flex items-start justify-between gap-2">
                    <div>
                      <div className="text-xs font-semibold text-slate-200">{spec.label}</div>
                      <div className="font-mono text-[10px] text-slate-400">
                        fw: <code>{spec.fw_key}</code> • range [{spec.min_val}, {spec.max_val}] {spec.unit}
                      </div>
                    </div>

                    {pend?.status === 'pending' ? (
                      <span className="inline-flex items-center gap-1 rounded border border-amber-500/40 bg-amber-500/15 px-1.5 py-0.5 font-mono text-[10px] text-amber-300">
                        <Clock className="h-2.5 w-2.5 animate-spin" />
                        Pending {pend.requested}
                      </span>
                    ) : pend?.status === 'timeout' || pend?.status === 'rejected' ? (
                      <span className="inline-flex items-center gap-1 rounded border border-red-500/40 bg-red-500/15 px-1.5 py-0.5 font-mono text-[10px] text-red-300">
                        <AlertTriangle className="h-2.5 w-2.5" />
                        {pend.status}
                      </span>
                    ) : (
                      <span className="inline-flex items-center gap-1 rounded border border-slate-700 bg-slate-900 px-1.5 py-0.5 font-mono text-[10px] text-emerald-300">
                        <CheckCircle2 className="h-2.5 w-2.5" />
                        {conf !== null && conf !== undefined
                          ? spec.kind === 'bool'
                            ? conf >= 0.5
                              ? 'ON (1)'
                              : 'OFF (0)'
                            : `${Number(conf.toFixed(2))} ${spec.unit}`
                          : 'unconfirmed'}
                      </span>
                    )}
                  </div>
                  <p className="mt-1 text-[11px] leading-snug text-slate-400">{spec.description}</p>
                </div>

                {spec.kind === 'bool' ? (
                  <div className="flex items-center justify-between pt-1">
                    <div className="flex items-center gap-1.5">
                      <button
                        type="button"
                        onClick={() => {
                          setDrafts((d) => ({ ...d, [spec.key]: '1' }));
                          setDirty((d) => ({ ...d, [spec.key]: true }));
                        }}
                        className={cn(
                          'rounded border px-2.5 py-1 font-mono text-xs',
                          Number(rawVal) >= 0.5
                            ? 'border-emerald-500/50 bg-emerald-500/20 text-emerald-200'
                            : 'border-slate-700 bg-slate-900 text-slate-400',
                        )}
                      >
                        Enabled (1)
                      </button>
                      <button
                        type="button"
                        onClick={() => {
                          setDrafts((d) => ({ ...d, [spec.key]: '0' }));
                          setDirty((d) => ({ ...d, [spec.key]: true }));
                        }}
                        className={cn(
                          'rounded border px-2.5 py-1 font-mono text-xs',
                          Number(rawVal) < 0.5
                            ? 'border-cyan-500/50 bg-cyan-500/20 text-cyan-200'
                            : 'border-slate-700 bg-slate-900 text-slate-400',
                        )}
                      >
                        Disabled (0)
                      </button>
                    </div>
                    <button
                      type="button"
                      onClick={() => void applyOne(spec)}
                      className="rounded border border-cyan-500/40 bg-cyan-500/20 px-2.5 py-1 text-xs font-semibold text-cyan-200 hover:bg-cyan-500/30"
                    >
                      Apply
                    </button>
                  </div>
                ) : (
                  <div className="flex items-center gap-2 pt-1">
                    <input
                      type="range"
                      min={spec.min_val}
                      max={spec.max_val}
                      step={spec.step}
                      value={Number.isFinite(numVal) ? numVal : spec.default}
                      onChange={(e) => {
                        setDirty((d) => ({ ...d, [spec.key]: true }));
                        setDrafts((d) => ({ ...d, [spec.key]: e.target.value }));
                      }}
                      className="h-1.5 flex-1 cursor-pointer accent-cyan-400"
                    />
                    <input
                      type="number"
                      min={spec.min_val}
                      max={spec.max_val}
                      step={spec.step}
                      value={rawVal}
                      onChange={(e) => {
                        setDirty((d) => ({ ...d, [spec.key]: true }));
                        setDrafts((d) => ({ ...d, [spec.key]: e.target.value }));
                      }}
                      className="w-20 rounded border border-slate-700 bg-slate-900 px-2 py-1 font-mono text-xs text-slate-100 tabular-nums focus:border-cyan-400 focus:outline-none"
                    />
                    <button
                      type="button"
                      onClick={() => void applyOne(spec)}
                      className="rounded border border-cyan-500/40 bg-cyan-500/20 px-2.5 py-1 text-xs font-semibold text-cyan-200 hover:bg-cyan-500/30"
                    >
                      Apply
                    </button>
                  </div>
                )}
              </div>
            );
          })}
        </div>
      </div>
    </Panel>
  );
}
