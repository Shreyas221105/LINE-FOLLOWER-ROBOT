import { useEffect, useRef, useState } from 'react';
import {
  AlertTriangle,
  Crosshair,
  Download,
  ImageDown,
  LocateFixed,
  Maximize2,
  RotateCcw,
  ZoomIn,
  ZoomOut,
} from 'lucide-react';
import { cn, fmtNum, fmtTime } from '../lib/utils';
import { robotStore, useRobotPath, useRobotSnapshot } from '../store/robotStore';
import type { ObstacleMarker, PathPoint } from '../types/robot';
import { Panel, StatusPill } from './ui/Panel';

interface CameraState {
  autoFit: boolean;
  centerX: number;
  centerY: number;
  pxPerMm: number;
  selectedObsId: number | null;
}

function segmentColor(state: string | null): string {
  switch (state) {
    case 'LINE_FOLLOWING':
    case 'MANUAL_FORWARD':
      return '#22c55e';
    case 'TURNING_LEFT':
    case 'TURNING_RIGHT':
    case 'SHARP_TURN':
    case 'SHARP_TURN_90_L':
    case 'SHARP_TURN_90_R':
    case 'JUNCTION_PROBE':
    case 'INTERSECTION':
      return '#60a5fa';
    case 'REVERSING':
    case 'LINE_LOST':
    case 'ARMING':
      return '#fbbf24';
    case 'OBSTACLE_DETECTED':
    case 'STOPPED_ALL_BLACK':
    case 'COMMS_TIMEOUT':
      return '#ef4444';
    default:
      return '#94a3b8';
  }
}

export function RobotPathMapPanel({ tall = false }: { tall?: boolean }) {
  const snap = useRobotSnapshot();
  const { points, obstacles } = useRobotPath();
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const dragRef = useRef<{ active: boolean; lastX: number; lastY: number }>({
    active: false,
    lastX: 0,
    lastY: 0,
  });

  const [autoFit, setAutoFit] = useState<boolean>(true);
  const [selectedObsId, setSelectedObsId] = useState<number | null>(null);
  const camRef = useRef<CameraState>({
    autoFit: true,
    centerX: 0,
    centerY: 0,
    pxPerMm: 0.45,
    selectedObsId: null,
  });

  useEffect(() => {
    camRef.current.autoFit = autoFit;
  }, [autoFit]);

  useEffect(() => {
    camRef.current.selectedObsId = selectedObsId;
  }, [selectedObsId]);

  useEffect(() => {
    let rafId = 0;

    const renderFrame = () => {
      const canvas = canvasRef.current;
      if (canvas) {
        const dpr = window.devicePixelRatio || 1;
        const rect = canvas.getBoundingClientRect();
        const w = Math.max(320, Math.round(rect.width));
        const h = Math.max(260, Math.round(rect.height));
        if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
          canvas.width = w * dpr;
          canvas.height = h * dpr;
        }
        const ctx = canvas.getContext('2d');
        if (ctx) {
          ctx.save();
          ctx.scale(dpr, dpr);
          drawPathMap(ctx, w, h, camRef.current);
          ctx.restore();
        }
      }
      rafId = requestAnimationFrame(renderFrame);
    };

    rafId = requestAnimationFrame(renderFrame);
    return () => cancelAnimationFrame(rafId);
  }, []);

  const zoomBy = (factor: number) => {
    setAutoFit(false);
    camRef.current.autoFit = false;
    camRef.current.pxPerMm = Math.max(0.05, Math.min(4.0, camRef.current.pxPerMm * factor));
  };

  const focusObstacle = (obs: ObstacleMarker) => {
    setSelectedObsId(obs.id);
    if (obs.obstacle_x_mm !== null && obs.obstacle_y_mm !== null) {
      setAutoFit(false);
      camRef.current.autoFit = false;
      camRef.current.centerX = obs.obstacle_x_mm;
      camRef.current.centerY = obs.obstacle_y_mm;
    }
  };

  const savePngSnapshot = () => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const link = document.createElement('a');
    link.download = `robot_path_map_${Date.now()}.png`;
    link.href = canvas.toDataURL('image/png');
    link.click();
  };

  const tel = snap?.telemetry;
  const pose = robotStore.getEffectivePose();
  const staleBackend = robotStore.backendPathSupported === false;
  const waitingForEncoders =
    tel?.running === 1 &&
    (tel.left_enc === 0 || tel.left_enc === null) &&
    (tel.right_enc === 0 || tel.right_enc === null);

  return (
    <Panel
      title="2D Robot Path Trace & Obstacle Map"
      subtitle="Estimated trajectory from STM32 encoders + HC-SR04 obstacle coordinates (schematic odometry)"
      badge={
        tel?.obstacle_detected === 1 ? (
          <StatusPill tone="red" pulse>
            OBSTACLE DETECTED ({obstacles.length} MARKED)
          </StatusPill>
        ) : obstacles.length > 0 ? (
          <StatusPill tone="amber">{obstacles.length} OBSTACLES MARKED</StatusPill>
        ) : (
          <StatusPill tone="cyan">{points.length} PATH PTS</StatusPill>
        )
      }
      actions={
        <div className="flex flex-wrap items-center gap-1.5">
          <button
            type="button"
            onClick={() => {
              setAutoFit(true);
              setSelectedObsId(null);
            }}
            className={cn(
              'inline-flex items-center gap-1 rounded border px-2 py-1 text-[11px] font-medium transition-colors',
              autoFit
                ? 'border-cyan-500/50 bg-cyan-500/20 text-cyan-200'
                : 'border-slate-700 bg-slate-900 text-slate-300 hover:bg-slate-800',
            )}
            title="Auto-frame complete path and obstacle markers"
          >
            <Maximize2 className="h-3 w-3" />
            Auto-Fit
          </button>

          <button
            type="button"
            onClick={() => zoomBy(1.28)}
            className="inline-flex items-center rounded border border-slate-700 bg-slate-900 p-1 text-slate-300 hover:bg-slate-800"
            title="Zoom in"
          >
            <ZoomIn className="h-3.5 w-3.5" />
          </button>
          <button
            type="button"
            onClick={() => zoomBy(0.78)}
            className="inline-flex items-center rounded border border-slate-700 bg-slate-900 p-1 text-slate-300 hover:bg-slate-800"
            title="Zoom out"
          >
            <ZoomOut className="h-3.5 w-3.5" />
          </button>

          <button
            type="button"
            onClick={() => {
              setSelectedObsId(null);
              void robotStore.clearPath();
            }}
            className="inline-flex items-center gap-1 rounded border border-slate-700 bg-slate-900 px-2 py-1 text-[11px] text-slate-300 hover:bg-slate-800"
            title="Clear path trace and reset map origin to (0, 0)"
          >
            <RotateCcw className="h-3 w-3" />
            Reset Path
          </button>

          <button
            type="button"
            onClick={savePngSnapshot}
            className="inline-flex items-center gap-1 rounded border border-slate-700 bg-slate-900 px-2 py-1 text-[11px] text-slate-200 hover:bg-slate-800"
            title="Save path map image as PNG"
          >
            <ImageDown className="h-3.5 w-3.5" />
            Map PNG
          </button>

          <button
            type="button"
            onClick={() => void robotStore.downloadPathCsv()}
            className="inline-flex items-center gap-1 rounded border border-cyan-500/45 bg-cyan-500/20 px-2.5 py-1 text-[11px] font-semibold text-cyan-200 hover:bg-cyan-500/30"
            title="Download robot path & obstacle coordinates CSV (robot_path.csv)"
          >
            <Download className="h-3.5 w-3.5" />
            Path CSV
          </button>
        </div>
      }
      bodyClassName="p-3"
    >
      {staleBackend && (
        <div className="mb-2.5 flex flex-wrap items-center justify-between gap-2 rounded border border-amber-500/45 bg-amber-950/65 px-3 py-1.5 font-mono text-[11px] text-amber-200">
          <span>
            Older backend server still running on port 8765 — plotting live browser path trace &amp; generating local{' '}
            <code>robot_path.csv</code>. Restart Terminal (<code>Ctrl+C</code> → <code>python -m backend.main</code>)
            for persistent server path logging.
          </span>
        </div>
      )}

      <div className="grid grid-cols-1 gap-3 lg:grid-cols-12">
        {/* Left: Interactive 2D Path Canvas */}
        <div className="lg:col-span-8">
          <div
            className={cn(
              'relative w-full overflow-hidden rounded-md border border-slate-800/90 bg-[#070b12] select-none',
              tall ? 'h-[470px]' : 'h-[340px]',
            )}
          >
            <canvas
              ref={canvasRef}
              className="h-full w-full cursor-grab active:cursor-grabbing"
              onMouseDown={(e) => {
                dragRef.current = { active: true, lastX: e.clientX, lastY: e.clientY };
              }}
              onMouseMove={(e) => {
                if (!dragRef.current.active) return;
                const dx = e.clientX - dragRef.current.lastX;
                const dy = e.clientY - dragRef.current.lastY;
                dragRef.current.lastX = e.clientX;
                dragRef.current.lastY = e.clientY;
                if (autoFit) setAutoFit(false);
                camRef.current.autoFit = false;
                camRef.current.centerX -= dx / camRef.current.pxPerMm;
                camRef.current.centerY += dy / camRef.current.pxPerMm;
              }}
              onMouseUp={() => {
                dragRef.current.active = false;
              }}
              onMouseLeave={() => {
                dragRef.current.active = false;
              }}
              onWheel={(e) => {
                e.preventDefault();
                const factor = e.deltaY < 0 ? 1.12 : 0.89;
                zoomBy(factor);
              }}
            />

            {/* Top-left Pose Pill */}
            <div className="pointer-events-none absolute top-2 left-11 flex flex-wrap items-center gap-2 font-mono text-[11px]">
              <span className="rounded border border-slate-800 bg-slate-950/90 px-2 py-0.5 text-slate-300 tabular-nums">
                X:{' '}
                <strong className="text-cyan-300">
                  {`${pose.x_mm.toFixed(0)} mm`}
                </strong>{' '}
                • Y:{' '}
                <strong className="text-cyan-300">
                  {`${pose.y_mm.toFixed(0)} mm`}
                </strong>{' '}
                • HDG:{' '}
                <strong className="text-emerald-300">
                  {`${pose.heading_deg.toFixed(1)}°`}
                </strong>
              </span>
            </div>

            {waitingForEncoders && (
              <div className="pointer-events-none absolute right-2.5 bottom-2.5 left-2.5 rounded border border-amber-500/40 bg-amber-950/85 px-2.5 py-1.5 font-mono text-[11px] text-amber-200">
                Encoders reading L={tel?.left_enc ?? 0}, R={tel?.right_enc ?? 0}. Waiting for PB9/PB8 wheel
                pulses to trace floor distance (stationary obstacle marks still plot ahead of origin).
              </div>
            )}
          </div>

          {/* Map Legend */}
          <div className="mt-2 flex flex-wrap items-center justify-between gap-2 rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-1.5 font-mono text-[10px] text-slate-400">
            <div className="flex flex-wrap items-center gap-3">
              <span className="inline-flex items-center gap-1">
                <span className="h-2 w-3 rounded-xs bg-emerald-400" /> Straight / PD
              </span>
              <span className="inline-flex items-center gap-1">
                <span className="h-2 w-3 rounded-xs bg-cyan-400" /> Turn / 90° Corner
              </span>
              <span className="inline-flex items-center gap-1">
                <span className="h-2 w-3 rounded-xs bg-amber-400" /> Line Lost / Reverse
              </span>
              <span className="inline-flex items-center gap-1 text-red-300">
                <AlertTriangle className="h-3 w-3 text-red-400" /> Obstacle Detected Mark
              </span>
              <span className="inline-flex items-center gap-1 text-slate-300">
                <Crosshair className="h-3 w-3 text-emerald-300" /> Origin (0,0)
              </span>
            </div>
            <span className="text-slate-500">Drag to pan • Scroll to zoom</span>
          </div>
        </div>

        {/* Right: Path Stats & Obstacle Marker Table */}
        <div className="flex flex-col gap-2.5 lg:col-span-4">
          <div className="grid grid-cols-2 gap-2">
            <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-2">
              <div className="text-[10px] tracking-wider text-slate-400 uppercase">Total Travel</div>
              <div className="font-mono text-sm font-semibold text-emerald-300 tabular-nums">
                {pose.total_distance_mm >= 1000
                  ? `${(pose.total_distance_mm / 1000).toFixed(2)} m`
                  : `${pose.total_distance_mm.toFixed(0)} mm`}
              </div>
            </div>
            <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-2">
              <div className="text-[10px] tracking-wider text-slate-400 uppercase">Obstacles Marked</div>
              <div
                className={cn(
                  'font-mono text-sm font-semibold tabular-nums',
                  obstacles.length > 0 ? 'text-red-300' : 'text-slate-300',
                )}
              >
                {obstacles.length}
              </div>
            </div>
            <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-2">
              <div className="text-[10px] tracking-wider text-slate-400 uppercase">Current Sonar</div>
              <div className="font-mono text-xs font-semibold text-cyan-300 tabular-nums">
                {tel?.ultra_ok === 1 && tel.obstacle_cm !== null
                  ? `${fmtNum(tel.obstacle_cm, 1, ' cm')}`
                  : 'No echo'}
              </div>
            </div>
            <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-2">
              <div className="text-[10px] tracking-wider text-slate-400 uppercase">Logged Path Pts</div>
              <div className="font-mono text-xs font-semibold text-slate-200 tabular-nums">
                {points.length}
              </div>
            </div>
          </div>

          {/* Marked Obstacles List */}
          <div className="flex flex-1 flex-col overflow-hidden rounded-md border border-slate-800/90 bg-[#080d16]">
            <div className="flex items-center justify-between border-b border-slate-800/90 bg-[#0d1420] px-2.5 py-1.5">
              <span className="flex items-center gap-1.5 text-[11px] font-semibold text-slate-200">
                <LocateFixed className="h-3.5 w-3.5 text-red-400" />
                Obstacle Marks on Path ({obstacles.length})
              </span>
              {selectedObsId !== null && (
                <button
                  type="button"
                  onClick={() => {
                    setSelectedObsId(null);
                    setAutoFit(true);
                  }}
                  className="font-mono text-[10px] text-cyan-300 hover:underline"
                >
                  Clear Focus
                </button>
              )}
            </div>

            <div className={cn('overflow-y-auto p-1.5', tall ? 'max-h-[345px]' : 'max-h-[215px]')}>
              {obstacles.length === 0 ? (
                <div className="px-2 py-8 text-center font-mono text-[11px] text-slate-500">
                  No obstacles detected on current path yet.
                  <div className="mt-1 text-[10px] text-slate-600">
                    When HC-SR04 triggers, the object coordinate (X, Y) is pinned on the map &amp; exported in{' '}
                    <code>robot_path.csv</code>.
                  </div>
                </div>
              ) : (
                <div className="flex flex-col gap-1">
                  {[...obstacles].reverse().map((obs) => {
                    const isSel = selectedObsId === obs.id;
                    return (
                      <button
                        key={obs.id}
                        type="button"
                        onClick={() => focusObstacle(obs)}
                        className={cn(
                          'flex flex-col gap-0.5 rounded border px-2 py-1.5 text-left font-mono text-[11px] transition-colors',
                          isSel
                            ? 'border-red-400/70 bg-red-500/20 text-red-100'
                            : 'border-slate-800/90 bg-[#0b111c] text-slate-300 hover:border-red-500/40 hover:bg-slate-900',
                        )}
                      >
                        <div className="flex items-center justify-between gap-2">
                          <span className="font-semibold text-red-300">
                            OBS #{obs.id}
                            {obs.obstacle_cm !== null ? ` • ${obs.obstacle_cm.toFixed(1)} cm` : ''}
                          </span>
                          <span className="text-[10px] text-slate-500 tabular-nums">
                            {fmtTime(obs.wall_ms)}
                          </span>
                        </div>
                        <div className="text-[10px] text-slate-400 tabular-nums">
                          Obj Est: ({obs.obstacle_x_mm?.toFixed(0) ?? '—'},{' '}
                          {obs.obstacle_y_mm?.toFixed(0) ?? '—'}) mm
                        </div>
                        <div className="text-[10px] text-slate-500 tabular-nums">
                          Robot Pose: ({obs.robot_x_mm.toFixed(0)}, {obs.robot_y_mm.toFixed(0)}) mm @{' '}
                          {obs.heading_deg.toFixed(1)}°
                        </div>
                      </button>
                    );
                  })}
                </div>
              )}
            </div>
          </div>
        </div>
      </div>
    </Panel>
  );
}

function chooseGridStepMm(pxPerMm: number): number {
  const candidates = [25, 50, 100, 200, 250, 500, 1000, 2000, 5000];
  for (const c of candidates) {
    if (c * pxPerMm >= 48) return c;
  }
  return 5000;
}

function formatAxisTick(mm: number, stepMm: number): string {
  if (Math.abs(mm) < 1e-3) return '0';
  if (stepMm >= 500 || Math.abs(mm) >= 1000) {
    const meters = mm / 1000;
    return Number.isInteger(meters) ? `${meters}m` : `${meters.toFixed(1)}m`;
  }
  return `${Math.round(mm)}`;
}

function drawPathMap(ctx: CanvasRenderingContext2D, w: number, h: number, cam: CameraState): void {
  const points: PathPoint[] = robotStore.pathPoints;
  const obstacles: ObstacleMarker[] = robotStore.pathObstacles;
  const snap = robotStore.getLatestSnapshotMutable();
  const der = snap?.derived;
  const tel = snap?.telemetry;
  const pose = robotStore.getEffectivePose();

  const curX = pose.x_mm;
  const curY = pose.y_mm;
  const curHdg = pose.heading_deg;

  const padL = 38;
  const padB = 22;
  const plotW = Math.max(200, w - padL - 8);
  const plotH = Math.max(180, h - padB - 8);

  // Auto-Fit bounds computation
  if (cam.autoFit) {
    let minX = points.length > 0 ? points[0].robot_x_mm : Math.min(0, curX);
    let maxX = points.length > 0 ? points[0].robot_x_mm : Math.max(0, curX);
    let minY = points.length > 0 ? points[0].robot_y_mm : Math.min(0, curY);
    let maxY = points.length > 0 ? points[0].robot_y_mm : Math.max(0, curY);

    minX = Math.min(minX, curX);
    maxX = Math.max(maxX, curX);
    minY = Math.min(minY, curY);
    maxY = Math.max(maxY, curY);

    for (const p of points) {
      if (p.robot_x_mm < minX) minX = p.robot_x_mm;
      if (p.robot_x_mm > maxX) maxX = p.robot_x_mm;
      if (p.robot_y_mm < minY) minY = p.robot_y_mm;
      if (p.robot_y_mm > maxY) maxY = p.robot_y_mm;
    }
    for (const o of obstacles) {
      if (o.obstacle_x_mm !== null && o.obstacle_y_mm !== null) {
        if (o.obstacle_x_mm < minX) minX = o.obstacle_x_mm;
        if (o.obstacle_x_mm > maxX) maxX = o.obstacle_x_mm;
        if (o.obstacle_y_mm < minY) minY = o.obstacle_y_mm;
        if (o.obstacle_y_mm > maxY) maxY = o.obstacle_y_mm;
      }
    }
    if (der?.obstacle_x_mm_est != null && der?.obstacle_y_mm_est != null) {
      minX = Math.min(minX, der.obstacle_x_mm_est);
      maxX = Math.max(maxX, der.obstacle_x_mm_est);
      minY = Math.min(minY, der.obstacle_y_mm_est);
      maxY = Math.max(maxY, der.obstacle_y_mm_est);
    }

    const spanX = Math.max(500, maxX - minX);
    const spanY = Math.max(500, maxY - minY);
    const padFactor = 0.8;
    const scaleX = (plotW * padFactor) / spanX;
    const scaleY = (plotH * padFactor) / spanY;
    cam.pxPerMm = Math.max(0.03, Math.min(1.5, Math.min(scaleX, scaleY)));
    cam.centerX = 0.5 * (minX + maxX);
    cam.centerY = 0.5 * (minY + maxY);
  }

  const plotCenterX = padL + plotW * 0.5;
  const plotCenterY = 8 + plotH * 0.5;
  const toScreen = (wx: number, wy: number): [number, number] => [
    plotCenterX + (wx - cam.centerX) * cam.pxPerMm,
    plotCenterY - (wy - cam.centerY) * cam.pxPerMm,
  ];

  // Clear background
  ctx.fillStyle = '#05080d';
  ctx.fillRect(0, 0, w, h);

  // Metric engineering grid inside plot region
  const stepMm = chooseGridStepMm(cam.pxPerMm);
  const worldLeft = cam.centerX - (plotW * 0.5) / cam.pxPerMm;
  const worldRight = cam.centerX + (plotW * 0.5) / cam.pxPerMm;
  const worldBottom = cam.centerY - (plotH * 0.5) / cam.pxPerMm;
  const worldTop = cam.centerY + (plotH * 0.5) / cam.pxPerMm;

  ctx.save();
  ctx.beginPath();
  ctx.rect(padL, 8, plotW, plotH);
  ctx.clip();

  ctx.lineWidth = 1;
  const startGx = Math.floor(worldLeft / stepMm) * stepMm;
  for (let gx = startGx; gx <= worldRight; gx += stepMm) {
    const [sx] = toScreen(gx, 0);
    ctx.strokeStyle = Math.abs(gx) < 1e-3 ? 'rgba(56, 189, 248, 0.28)' : 'rgba(30, 41, 59, 0.55)';
    ctx.beginPath();
    ctx.moveTo(sx, 8);
    ctx.lineTo(sx, 8 + plotH);
    ctx.stroke();
  }
  const startGy = Math.floor(worldBottom / stepMm) * stepMm;
  for (let gy = startGy; gy <= worldTop; gy += stepMm) {
    const [, sy] = toScreen(0, gy);
    ctx.strokeStyle = Math.abs(gy) < 1e-3 ? 'rgba(56, 189, 248, 0.28)' : 'rgba(30, 41, 59, 0.55)';
    ctx.beginPath();
    ctx.moveTo(padL, sy);
    ctx.lineTo(padL + plotW, sy);
    ctx.stroke();
  }

  // Origin (0,0) Marker
  const [ox, oy] = toScreen(0, 0);
  ctx.save();
  ctx.strokeStyle = '#34d399';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(ox, oy, 5.5, 0, Math.PI * 2);
  ctx.moveTo(ox - 9, oy);
  ctx.lineTo(ox + 9, oy);
  ctx.moveTo(ox, oy - 9);
  ctx.lineTo(ox, oy + 9);
  ctx.stroke();
  ctx.fillStyle = '#6ee7b7';
  ctx.font = '600 9px "JetBrains Mono", monospace';
  ctx.textAlign = 'left';
  ctx.fillText('START (0,0)', ox + 8, oy - 6);
  ctx.restore();

  // Draw Path Polyline segmented by state + clean vertex dots (Trajectory Plotter style)
  if (points.length >= 2) {
    ctx.save();
    ctx.lineWidth = 2.4;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    for (let i = 1; i < points.length; i++) {
      const a = points[i - 1];
      const b = points[i];
      const [ax, ay] = toScreen(a.robot_x_mm, a.robot_y_mm);
      const [bx, by] = toScreen(b.robot_x_mm, b.robot_y_mm);
      ctx.strokeStyle = segmentColor(b.robot_state);
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      ctx.lineTo(bx, by);
      ctx.stroke();
    }
    ctx.restore();
  }

  // Draw Trajectory Waypoint Dots (START, turns, state switches, or >= 14px screen spacing)
  if (points.length > 0) {
    let lastDotX = -9999;
    let lastDotY = -9999;
    for (let i = 0; i < points.length; i++) {
      const p = points[i];
      const [px, py] = toScreen(p.robot_x_mm, p.robot_y_mm);
      const isMilestone =
        i === 0 ||
        p.event_mark === 'SHARP_TURN_90_L' ||
        p.event_mark === 'SHARP_TURN_90_R' ||
        p.event_mark === 'INTERSECTION' ||
        p.event_mark === 'LINE_LOST' ||
        p.event_mark === 'OBSTACLE_DETECTED';
      const spacing = Math.hypot(px - lastDotX, py - lastDotY);
      if (isMilestone || spacing >= 14) {
        lastDotX = px;
        lastDotY = py;
        ctx.save();
        ctx.fillStyle = i === 0 ? '#22c55e' : segmentColor(p.robot_state);
        ctx.strokeStyle = '#05080d';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.arc(px, py, isMilestone ? 3.8 : 2.8, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        ctx.restore();
      }
    }
  }

  // Draw Marked Obstacle Points + Sightlines
  for (const obs of obstacles) {
    const [rx, ry] = toScreen(obs.robot_x_mm, obs.robot_y_mm);
    const oxW = obs.obstacle_x_mm ?? obs.robot_x_mm;
    const oyW = obs.obstacle_y_mm ?? obs.robot_y_mm;
    const [tx, ty] = toScreen(oxW, oyW);
    const selected = cam.selectedObsId === obs.id;

    ctx.save();
    // Sightline from detection pose to obstacle coordinate
    ctx.strokeStyle = selected ? 'rgba(251, 191, 36, 0.85)' : 'rgba(248, 113, 113, 0.55)';
    ctx.lineWidth = selected ? 2 : 1.2;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(tx, ty);
    ctx.stroke();
    ctx.setLineDash([]);

    // Robot trigger dot
    ctx.fillStyle = 'rgba(248, 113, 113, 0.75)';
    ctx.beginPath();
    ctx.arc(rx, ry, 3, 0, Math.PI * 2);
    ctx.fill();

    // Obstacle hazard target ring & warning triangle
    if (selected) {
      ctx.strokeStyle = '#fbbf24';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(tx, ty, 15, 0, Math.PI * 2);
      ctx.stroke();
    }

    ctx.fillStyle = 'rgba(239, 68, 68, 0.2)';
    ctx.strokeStyle = selected ? '#fbbf24' : '#ef4444';
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(tx, ty - 9);
    ctx.lineTo(tx - 8, ty + 6);
    ctx.lineTo(tx + 8, ty + 6);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Label pill next to obstacle mark
    const label = obs.obstacle_cm !== null ? `OBS#${obs.id} ${obs.obstacle_cm.toFixed(0)}cm` : `OBS#${obs.id}`;
    ctx.font = '700 9px "JetBrains Mono", monospace';
    const textW = ctx.measureText(label).width;
    ctx.fillStyle = 'rgba(15, 23, 42, 0.9)';
    ctx.strokeStyle = selected ? '#fbbf24' : 'rgba(239, 68, 68, 0.65)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(tx + 10, ty - 8, textW + 8, 14, 3);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = selected ? '#fde68a' : '#fca5a5';
    ctx.textAlign = 'left';
    ctx.fillText(label, tx + 14, ty + 2);
    ctx.restore();
  }

  // Draw Live Robot Pose & Heading + Active Sonar Cone
  const [rcx, rcy] = toScreen(curX, curY);
  const hdgRad = (curHdg * Math.PI) / 180;
  ctx.save();
  ctx.translate(rcx, rcy);
  ctx.rotate(hdgRad);

  // Forward HC-SR04 Ultrasonic Cone
  if (tel?.ultra_ok === 1 && tel.obstacle_cm !== null) {
    const blocked = tel.obstacle_detected === 1;
    const coneLenPx = Math.max(18, Math.min(90, tel.obstacle_cm * 10 * cam.pxPerMm));
    ctx.fillStyle = blocked ? 'rgba(239, 68, 68, 0.22)' : 'rgba(34, 211, 238, 0.1)';
    ctx.strokeStyle = blocked ? 'rgba(239, 68, 68, 0.85)' : 'rgba(34, 211, 238, 0.45)';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(0, -10);
    ctx.arc(0, -10, coneLenPx, -Math.PI * 0.66, -Math.PI * 0.34, false);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
  }

  // Directional robot marker triangle/footprint
  ctx.fillStyle = tel?.running === 1 ? '#10b981' : '#38bdf8';
  ctx.strokeStyle = '#070b12';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(0, -12);
  ctx.lineTo(-8, 9);
  ctx.lineTo(0, 5);
  ctx.lineTo(8, 9);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();
  ctx.restore();
  ctx.restore(); // end clip

  // Axis Border + Numbered X/Y Ticks (Trajectory Plotter style)
  ctx.save();
  ctx.strokeStyle = '#334155';
  ctx.lineWidth = 1;
  ctx.strokeRect(padL, 8, plotW, plotH);

  ctx.fillStyle = '#94a3b8';
  ctx.font = '500 10px "JetBrains Mono", monospace';
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for (let gy = startGy; gy <= worldTop; gy += stepMm) {
    const [, sy] = toScreen(0, gy);
    if (sy >= 14 && sy <= 8 + plotH - 6) {
      ctx.fillText(formatAxisTick(gy, stepMm), padL - 5, sy);
    }
  }

  ctx.textAlign = 'center';
  ctx.textBaseline = 'top';
  for (let gx = startGx; gx <= worldRight; gx += stepMm) {
    const [sx] = toScreen(gx, 0);
    if (sx >= padL + 14 && sx <= padL + plotW - 14) {
      ctx.fillText(formatAxisTick(gx, stepMm), sx, 8 + plotH + 5);
    }
  }

  // Metric Scale Bar + Axis Helper
  const barPx = stepMm * cam.pxPerMm;
  ctx.strokeStyle = '#64748b';
  ctx.lineWidth = 2;
  const bx = padL + 10;
  const by = 8 + plotH - 10;
  ctx.beginPath();
  ctx.moveTo(bx, by - 4);
  ctx.lineTo(bx, by);
  ctx.lineTo(bx + barPx, by);
  ctx.lineTo(bx + barPx, by - 4);
  ctx.stroke();
  ctx.fillStyle = '#94a3b8';
  ctx.font = '600 9px "JetBrains Mono", monospace';
  ctx.textAlign = 'left';
  ctx.textBaseline = 'alphabetic';
  const stepLabel = stepMm >= 1000 ? `${(stepMm / 1000).toFixed(stepMm % 1000 === 0 ? 0 : 1)} m` : `${stepMm} mm`;
  ctx.fillText(`GRID: ${stepLabel}`, bx, by - 7);

  ctx.textAlign = 'right';
  ctx.fillStyle = '#64748b';
  ctx.fillText('FWD (0°) ↑  •  RIGHT (+90°) →', w - 14, 22);
  ctx.restore();
}
