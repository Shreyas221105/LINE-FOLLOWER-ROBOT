import { useEffect, useRef, useState } from 'react';
import uPlot from 'uplot';
import { RotateCcw } from 'lucide-react';
import { cn } from '../lib/utils';
import { robotStore } from '../store/robotStore';
import type { HistorySample } from '../types/robot';

export interface SeriesDef {
  key: string;
  label: string;
  color: string;
  width?: number;
  dash?: number[];
  step?: boolean;
  value: (s: HistorySample) => number | null;
}

interface TimeSeriesChartProps {
  title: string;
  subtitle?: string;
  height?: number;
  windowSec: number; // 0 = all available
  paused: boolean;
  series: SeriesDef[];
  yRange?: [number, number];
  ySplits?: number[];
  yAxisSize?: number;
  yTickFormatter?: (vals: number[]) => string[];
  className?: string;
  compact?: boolean;
}

export function TimeSeriesChart({
  title,
  subtitle,
  height = 175,
  windowSec,
  paused,
  series,
  yRange,
  ySplits,
  yAxisSize,
  yTickFormatter,
  className,
  compact = false,
}: TimeSeriesChartProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const plotRef = useRef<uPlot | null>(null);
  const zoomedRef = useRef(false);
  const [isZoomed, setIsZoomed] = useState(false);
  const [hidden, setHidden] = useState<Record<string, boolean>>({});
  const pausedRef = useRef(paused);
  const windowSecRef = useRef(windowSec);
  const hiddenRef = useRef(hidden);

  pausedRef.current = paused;
  windowSecRef.current = windowSec;
  hiddenRef.current = hidden;

  const buildData = (): uPlot.AlignedData => {
    const samples = robotStore.history;
    if (samples.length === 0) {
      return [[], ...series.map(() => [])];
    }
    const latestWall = samples[samples.length - 1].wall_ms;
    const minWall = windowSecRef.current > 0 ? latestWall - windowSecRef.current * 1000 : 0;
    const filtered = windowSecRef.current > 0 ? samples.filter((s) => s.wall_ms >= minWall) : samples;

    const xs = filtered.map((s) => s.wall_ms / 1000);
    const ys = series.map((ser) =>
      filtered.map((s) => {
        const v = ser.value(s);
        return v === null || v === undefined || !Number.isFinite(v) ? null : v;
      }),
    );
    return [xs, ...ys] as uPlot.AlignedData;
  };

  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;

    const width = Math.max(240, el.clientWidth);
    const opts: uPlot.Options = {
      width,
      height,
      padding: [10, 10, 0, 0],
      cursor: {
        drag: { x: true, y: false, uni: 10 },
        sync: { key: 'robot-telem-sync' },
      },
      legend: {
        show: !compact,
      },
      scales: {
        x: { time: true },
        y: yRange
          ? {
              auto: false,
              range: () => yRange,
            }
          : { auto: true },
      },
      axes: [
        {
          stroke: '#64748b',
          grid: { stroke: 'rgba(30, 41, 59, 0.6)', width: 1 },
          ticks: { stroke: 'rgba(51, 65, 85, 0.6)', width: 1 },
          font: '10px "JetBrains Mono", monospace',
        },
        {
          stroke: '#64748b',
          size: yAxisSize ?? (compact ? 38 : 48),
          grid: { stroke: 'rgba(30, 41, 59, 0.6)', width: 1 },
          ticks: { stroke: 'rgba(51, 65, 85, 0.6)', width: 1 },
          font: '10px "JetBrains Mono", monospace',
          ...(ySplits ? { splits: () => ySplits } : {}),
          ...(yTickFormatter ? { values: (_u, vals) => yTickFormatter(vals) } : {}),
        },
      ],
      series: [
        {
          label: 'Time',
          value: (_u, v) => (v == null ? '—' : new Date(v * 1000).toLocaleTimeString('en-GB', { hour12: false })),
        },
        ...series.map((s) => ({
          label: s.label,
          stroke: s.color,
          width: s.width ?? 1.75,
          dash: s.dash,
          show: !hiddenRef.current[s.key],
          spanGaps: false,
          paths: s.step ? uPlot.paths.stepped!({ align: 1 }) : undefined,
        })),
      ],
      hooks: {
        setSelect: [
          (u) => {
            if (u.select.width > 4) {
              const min = u.posToVal(u.select.left, 'x');
              const max = u.posToVal(u.select.left + u.select.width, 'x');
              zoomedRef.current = true;
              setIsZoomed(true);
              u.setScale('x', { min, max });
              u.setSelect({ left: 0, width: 0, top: 0, height: 0 }, false);
            }
          },
        ],
      },
    };

    const plot = new uPlot(opts, buildData(), el);
    plotRef.current = plot;

    const ro = new ResizeObserver((entries) => {
      for (const entry of entries) {
        const nextW = Math.max(240, Math.floor(entry.contentRect.width));
        plot.setSize({ width: nextW, height });
      }
    });
    ro.observe(el);

    let rafPending = false;
    const unsub = robotStore.subscribeHistory(() => {
      if (pausedRef.current || zoomedRef.current || rafPending) return;
      rafPending = true;
      requestAnimationFrame(() => {
        rafPending = false;
        if (!plotRef.current || pausedRef.current || zoomedRef.current) return;
        plotRef.current.setData(buildData());
      });
    });

    return () => {
      unsub();
      ro.disconnect();
      plot.destroy();
      plotRef.current = null;
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [height, compact, series.map((s) => s.key).join('|')]);

  // Refresh when windowSec or unpaused changes
  useEffect(() => {
    if (!plotRef.current || zoomedRef.current || paused) return;
    plotRef.current.setData(buildData());
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [windowSec, paused]);

  const toggleSeries = (idx: number, key: string) => {
    const nextHidden = !hidden[key];
    setHidden((prev) => ({ ...prev, [key]: nextHidden }));
    plotRef.current?.setSeries(idx + 1, { show: !nextHidden });
  };

  const resetZoom = () => {
    zoomedRef.current = false;
    setIsZoomed(false);
    plotRef.current?.setData(buildData());
  };

  return (
    <div
      className={cn(
        'flex flex-col rounded-md border border-slate-800/80 bg-[#0b111c] p-2.5',
        className,
      )}
    >
      <div className="mb-1.5 flex flex-wrap items-center justify-between gap-2">
        <div className="min-w-0">
          <div className="flex items-center gap-2">
            <h3 className="text-xs font-semibold text-slate-200">{title}</h3>
            {subtitle && <span className="font-mono text-[10px] text-slate-400">{subtitle}</span>}
          </div>
        </div>
        <div className="flex flex-wrap items-center gap-1.5">
          {series.map((s, idx) => (
            <button
              key={s.key}
              type="button"
              onClick={() => toggleSeries(idx, s.key)}
              className={cn(
                'inline-flex items-center gap-1 rounded border px-1.5 py-0.5 font-mono text-[10px] transition-opacity',
                hidden[s.key]
                  ? 'border-slate-800 bg-slate-900/50 text-slate-500 opacity-50'
                  : 'border-slate-700/80 bg-slate-900 text-slate-200',
              )}
            >
              <span className="h-2 w-2 rounded-full" style={{ backgroundColor: s.color }} />
              {s.label}
            </button>
          ))}
          {isZoomed && (
            <button
              type="button"
              onClick={resetZoom}
              className="inline-flex items-center gap-1 rounded border border-cyan-500/40 bg-cyan-500/15 px-1.5 py-0.5 font-mono text-[10px] text-cyan-200 hover:bg-cyan-500/25"
            >
              <RotateCcw className="h-2.5 w-2.5" />
              Reset Zoom
            </button>
          )}
        </div>
      </div>

      <div ref={containerRef} className="w-full" onDoubleClick={resetZoom} />
    </div>
  );
}
