import { useState } from 'react';
import { Download, Layers, Pause, Play, SplitSquareHorizontal, Trash2 } from 'lucide-react';
import { cn, STATE_ORDER, stateToCode } from '../lib/utils';
import { apiUrl, robotStore, useChartsPaused } from '../store/robotStore';
import { TimeSeriesChart } from './TimeSeriesChart';
import { Panel, StatusPill } from './ui/Panel';

const WINDOWS = [
  { label: '10s', sec: 10 },
  { label: '30s', sec: 30 },
  { label: '60s', sec: 60 },
  { label: '3m', sec: 180 },
  { label: 'All', sec: 0 },
];

export function TelemetryChartsPanel() {
  const paused = useChartsPaused();
  const [windowSec, setWindowSec] = useState<number>(30);
  const [combinedView, setCombinedView] = useState<boolean>(false);

  return (
    <Panel
      title="Real-Time Telemetry Oscilloscope (8 Channels)"
      subtitle="Drag horizontally on any chart to zoom • Double-click to reset zoom"
      badge={
        paused ? (
          <StatusPill tone="amber">PAUSED</StatusPill>
        ) : (
          <StatusPill tone="emerald" pulse>
            LIVE STREAM
          </StatusPill>
        )
      }
      actions={
        <div className="flex flex-wrap items-center gap-1.5">
          {/* Time Window Selector */}
          <div className="flex items-center rounded border border-slate-700/80 bg-[#0b111c] p-0.5 font-mono text-[11px]">
            {WINDOWS.map((w) => (
              <button
                key={w.label}
                type="button"
                onClick={() => setWindowSec(w.sec)}
                className={cn(
                  'rounded px-2 py-0.5 transition-colors',
                  windowSec === w.sec
                    ? 'bg-cyan-500/20 text-cyan-200 ring-1 ring-cyan-500/40'
                    : 'text-slate-400 hover:text-slate-200',
                )}
              >
                {w.label}
              </button>
            ))}
          </div>

          {/* Combine vs Separate toggle */}
          <button
            type="button"
            onClick={() => setCombinedView((v) => !v)}
            className="inline-flex items-center gap-1 rounded border border-slate-700 bg-slate-900 px-2 py-1 text-[11px] text-slate-200 hover:bg-slate-800"
            title="Switch between separate 8-panel layout and combined overlay groups"
          >
            {combinedView ? <SplitSquareHorizontal className="h-3.5 w-3.5" /> : <Layers className="h-3.5 w-3.5" />}
            {combinedView ? 'Separate (8)' : 'Combined'}
          </button>

          {/* Pause / Resume */}
          <button
            type="button"
            onClick={() => robotStore.setChartsPaused(!paused)}
            className={cn(
              'inline-flex items-center gap-1 rounded border px-2.5 py-1 text-[11px] font-medium',
              paused
                ? 'border-emerald-500/40 bg-emerald-500/15 text-emerald-200 hover:bg-emerald-500/25'
                : 'border-amber-500/40 bg-amber-500/15 text-amber-200 hover:bg-amber-500/25',
            )}
          >
            {paused ? <Play className="h-3.5 w-3.5" /> : <Pause className="h-3.5 w-3.5" />}
            {paused ? 'Resume' : 'Pause'}
          </button>

          {/* Clear History */}
          <button
            type="button"
            onClick={() => void robotStore.clearBackendHistory()}
            className="inline-flex items-center gap-1 rounded border border-slate-700 bg-slate-900 px-2 py-1 text-[11px] text-slate-300 hover:bg-slate-800"
          >
            <Trash2 className="h-3.5 w-3.5" />
            Clear
          </button>

          {/* Export CSV */}
          <a
            href={apiUrl('/api/export/telemetry.csv')}
            className="inline-flex items-center gap-1 rounded border border-cyan-500/40 bg-cyan-500/15 px-2.5 py-1 text-[11px] font-medium text-cyan-200 hover:bg-cyan-500/25"
          >
            <Download className="h-3.5 w-3.5" />
            Telemetry CSV
          </a>

          <button
            type="button"
            onClick={() => void robotStore.downloadPathCsv()}
            className="inline-flex items-center gap-1 rounded border border-emerald-500/40 bg-emerald-500/15 px-2.5 py-1 text-[11px] font-medium text-emerald-200 hover:bg-emerald-500/25"
            title="Download robot path coordinates & obstacle marks CSV"
          >
            <Download className="h-3.5 w-3.5" />
            Path CSV
          </button>
        </div>
      }
    >
      {combinedView ? (
        <div className="grid grid-cols-1 gap-3">
          <TimeSeriesChart
            title="Combined Motion: PWM %, Wheel RPM & PID Error"
            height={230}
            windowSec={windowSec}
            paused={paused}
            series={[
              { key: 'left_pwm', label: 'L PWM %', color: '#34d399', value: (s) => s.left_pwm },
              { key: 'right_pwm', label: 'R PWM %', color: '#38bdf8', value: (s) => s.right_pwm },
              { key: 'left_rpm', label: 'L RPM', color: '#fbbf24', dash: [4, 3], value: (s) => s.left_rpm },
              { key: 'right_rpm', label: 'R RPM', color: '#a78bfa', dash: [4, 3], value: (s) => s.right_rpm },
              { key: 'error_x10', label: 'Error ×10', color: '#f87171', value: (s) => (s.error !== null ? s.error * 10 : null) },
            ]}
          />
          <TimeSeriesChart
            title="Combined Controller: P Term, D Term, Correction, Kp & Kd"
            height={210}
            windowSec={windowSec}
            paused={paused}
            series={[
              { key: 'p_term', label: 'P Term', color: '#38bdf8', value: (s) => s.p_term },
              { key: 'd_term', label: 'D Term', color: '#a78bfa', value: (s) => s.d_term },
              { key: 'correction', label: 'Correction', color: '#fbbf24', width: 2, value: (s) => s.correction },
              { key: 'kp', label: 'Kp', color: '#22d3ee', dash: [5, 3], value: (s) => s.kp },
              { key: 'kd', label: 'Kd', color: '#f472b6', dash: [5, 3], value: (s) => s.kd },
            ]}
          />
          <TimeSeriesChart
            title="Combined Sensing & State: 8 IR Sensors + Encoders"
            height={210}
            windowSec={windowSec}
            paused={paused}
            series={[
              ...[0, 1, 2, 3, 4, 5, 6, 7].map((i) => ({
                key: `s${i}`,
                label: `S${i + 1}`,
                color: ['#f59e0b', '#fbbf24', '#38bdf8', '#34d399', '#2dd4bf', '#60a5fa', '#c084fc', '#f472b6'][i],
                step: true,
                value: (s: { sensors: number[] | null }) => (s.sensors ? (7 - i) * 1.4 + s.sensors[i] * 0.85 : null),
              })),
            ]}
          />
        </div>
      ) : (
        <div className="grid grid-cols-1 gap-3 xl:grid-cols-2">
          {/* 1. Left & Right Motor PWM */}
          <TimeSeriesChart
            title="1. Left & Right Motor PWM (%)"
            subtitle="Requested vs actual applied duty"
            height={175}
            windowSec={windowSec}
            paused={paused}
            series={[
              { key: 'left_pwm', label: 'L Applied PWM', color: '#34d399', width: 2, value: (s) => s.left_pwm },
              { key: 'right_pwm', label: 'R Applied PWM', color: '#38bdf8', width: 2, value: (s) => s.right_pwm },
              { key: 'left_req', label: 'L Req Cmd', color: '#6ee7b7', dash: [4, 3], value: (s) => s.left_req },
              { key: 'right_req', label: 'R Req Cmd', color: '#7dd3fc', dash: [4, 3], value: (s) => s.right_req },
            ]}
          />

          {/* 2. Left & Right Wheel RPM */}
          <TimeSeriesChart
            title="2. Left & Right Wheel RPM (Derived)"
            subtitle="20 PPR encoder window estimate"
            height={175}
            windowSec={windowSec}
            paused={paused}
            series={[
              { key: 'left_rpm', label: 'Left RPM', color: '#fbbf24', width: 2, value: (s) => s.left_rpm },
              { key: 'right_rpm', label: 'Right RPM', color: '#a78bfa', width: 2, value: (s) => s.right_rpm },
            ]}
          />

          {/* 3. PID Error */}
          <TimeSeriesChart
            title="3. PID Error & ΔError"
            subtitle="Weighted IR error (-7..+7)"
            height={175}
            windowSec={windowSec}
            paused={paused}
            series={[
              { key: 'error', label: 'Error', color: '#22d3ee', width: 2, value: (s) => s.error },
              { key: 'prev_error', label: 'Previous Error', color: '#64748b', dash: [3, 3], value: (s) => s.previous_error },
              { key: 'delta_error', label: 'ΔError', color: '#f59e0b', value: (s) => s.delta_error },
            ]}
          />

          {/* 4. PID Correction */}
          <TimeSeriesChart
            title="4. PID Correction Breakdown"
            subtitle="P + D = Correction"
            height={175}
            windowSec={windowSec}
            paused={paused}
            series={[
              { key: 'p_term', label: 'P Term', color: '#38bdf8', value: (s) => s.p_term },
              { key: 'd_term', label: 'D Term', color: '#a78bfa', value: (s) => s.d_term },
              { key: 'correction', label: 'Final Correction', color: '#fbbf24', width: 2, value: (s) => s.correction },
            ]}
          />

          {/* 5. Kp and Kd over time */}
          <TimeSeriesChart
            title="5. Kp, Kd & Base Speed Over Time"
            subtitle="Confirmed firmware gains"
            height={175}
            windowSec={windowSec}
            paused={paused}
            series={[
              { key: 'kp', label: 'Kp', color: '#22d3ee', step: true, value: (s) => s.kp },
              { key: 'kd', label: 'Kd', color: '#a78bfa', step: true, value: (s) => s.kd },
              { key: 'base_speed', label: 'Base Speed %', color: '#34d399', step: true, value: (s) => s.base_speed },
            ]}
          />

          {/* 6. Eight Sensor States */}
          <TimeSeriesChart
            title="6. Eight IR Sensor Channels (S1..S8)"
            subtitle="Stacked digital logic trace (S1 top .. S8 bottom)"
            height={195}
            windowSec={windowSec}
            paused={paused}
            yRange={[-0.2, 11.4]}
            yAxisSize={40}
            ySplits={[0.42, 1.82, 3.22, 4.62, 6.02, 7.42, 8.82, 10.22]}
            yTickFormatter={(vals) =>
              vals.map((v) => {
                const idx = Math.round(7 - (v - 0.42) / 1.4);
                return idx >= 0 && idx < 8 ? `S${idx + 1}` : '';
              })
            }
            series={[0, 1, 2, 3, 4, 5, 6, 7].map((i) => ({
              key: `ir_${i}`,
              label: `S${i + 1}`,
              color: ['#f59e0b', '#fbbf24', '#38bdf8', '#34d399', '#2dd4bf', '#60a5fa', '#c084fc', '#f472b6'][i],
              step: true,
              value: (s) => (s.sensors ? (7 - i) * 1.4 + s.sensors[i] * 0.85 : null),
            }))}
          />

          {/* 7. Encoder Counts */}
          <TimeSeriesChart
            title="7. Cumulative Encoder Pulse Counts"
            subtitle="PB9 (Left) & PB8 (Right)"
            height={175}
            windowSec={windowSec}
            paused={paused}
            series={[
              { key: 'left_enc', label: 'Left Ticks', color: '#34d399', width: 2, value: (s) => s.left_enc },
              { key: 'right_enc', label: 'Right Ticks', color: '#38bdf8', width: 2, value: (s) => s.right_enc },
            ]}
          />

          {/* 8. Robot Operating State */}
          <TimeSeriesChart
            title="8. Robot Operating State & Ultrasonic Obstacle"
            subtitle="Stepped state index + HC-SR04 obstacle distance"
            height={195}
            windowSec={windowSec}
            paused={paused}
            yRange={[-0.5, STATE_ORDER.length - 0.5]}
            yAxisSize={124}
            ySplits={STATE_ORDER.map((_, idx) => idx)}
            yTickFormatter={(vals) => vals.map((v) => STATE_ORDER[Math.round(v)] ?? '')}
            series={[
              {
                key: 'state',
                label: 'State Code',
                color: '#22d3ee',
                step: true,
                width: 2,
                value: (s) => (s.robot_state ? stateToCode(s.robot_state) : null),
              },
              {
                key: 'obs_flag',
                label: 'Obstacle (×10)',
                color: '#ef4444',
                step: true,
                value: (s) => (s.obstacle_detected !== null ? s.obstacle_detected * 10 : null),
              },
            ]}
          />

          {/* 9. Ultrasonic Distance */}
          <TimeSeriesChart
            title="9. Ultrasonic Distance (HC-SR04 A3/A2)"
            subtitle="Distance in cm (null when no echo)"
            height={175}
            windowSec={windowSec}
            paused={paused}
            className="xl:col-span-2"
            series={[
              { key: 'obs_cm', label: 'Distance (cm)', color: '#22d3ee', width: 2, value: (s) => s.obstacle_cm },
            ]}
          />
        </div>
      )}
    </Panel>
  );
}
