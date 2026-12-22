import { useEffect, useRef } from 'react';
import { fmtNum, getRobotStateStyle } from '../lib/utils';
import { robotStore, useRobotSnapshot } from '../store/robotStore';
import { Panel, StatusPill } from './ui/Panel';

export function RobotSchematicCanvas() {
  const snap = useRobotSnapshot();
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const wheelPhaseRef = useRef<{ left: number; right: number; lastTs: number }>({
    left: 0,
    right: 0,
    lastTs: performance.now(),
  });

  useEffect(() => {
    let rafId = 0;

    const draw = (now: number) => {
      const canvas = canvasRef.current;
      if (canvas) {
        const dpr = window.devicePixelRatio || 1;
        const rect = canvas.getBoundingClientRect();
        const w = Math.max(300, Math.round(rect.width));
        const h = Math.max(260, Math.round(rect.height));
        if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
          canvas.width = w * dpr;
          canvas.height = h * dpr;
        }
        const ctx = canvas.getContext('2d');
        if (ctx) {
          ctx.save();
          ctx.scale(dpr, dpr);
          renderSchematic(ctx, w, h, now, wheelPhaseRef.current);
          ctx.restore();
        }
      }
      rafId = requestAnimationFrame(draw);
    };

    rafId = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(rafId);
  }, []);

  const tel = snap?.telemetry;
  const der = snap?.derived;
  const obsThresholdCm = snap?.params.confirmed?.obstacle_stop_cm ?? 18;
  const obsPct =
    tel?.ultra_ok === 1 && tel.obstacle_cm !== null
      ? Math.max(0, Math.min(100, (tel.obstacle_cm / 100) * 100))
      : 0;
  const threshPct = Math.max(0, Math.min(100, (obsThresholdCm / 100) * 100));

  return (
    <Panel
      title="2D Robot Schematic Overview"
      subtitle="Telemetry-driven top-down kinematics"
      badge={
        <StatusPill tone="cyan">
          SCHEMATIC ESTIMATE
        </StatusPill>
      }
      actions={
        <div className="flex items-center gap-2 font-mono text-[11px] text-slate-400">
          <span>
            HDG:{' '}
            <strong className="text-slate-200 tabular-nums">
              {der ? `${der.heading_deg_est.toFixed(1)}°` : '—'}
            </strong>
          </span>
          <span>•</span>
          <span>
            MODE: <strong className="text-cyan-300">{tel?.mode ?? '—'}</strong>
          </span>
        </div>
      }
      className="h-full"
      bodyClassName="flex flex-col gap-2.5 p-3"
    >
      <div className="relative h-[300px] w-full overflow-hidden rounded-md border border-slate-800/90 bg-[#070b12]">
        <canvas ref={canvasRef} className="h-full w-full" />
        <div className="pointer-events-none absolute top-2 left-2.5 flex items-center gap-2">
          {tel?.robot_state && (
            <span
              className={`rounded border px-2 py-0.5 font-mono text-[11px] font-semibold ${getRobotStateStyle(tel.robot_state)}`}
            >
              {tel.robot_state}
            </span>
          )}
        </div>
        <div className="pointer-events-none absolute right-2.5 bottom-2 rounded border border-slate-800/90 bg-slate-950/85 px-2 py-1 font-mono text-[10px] text-slate-400">
          Schematic View — Odometry estimated from 20 PPR encoders (not absolute track coordinates)
        </div>
      </div>

      {/* Ultrasonic Front Proximity Bar */}
      <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-2">
        <div className="mb-1 flex flex-wrap items-center justify-between gap-2 font-mono text-[11px]">
          <span className="text-slate-400">
            Front Ultrasonic (TRIG A3/PB0 • ECHO A2/PA4)
          </span>
          <div className="flex items-center gap-2">
            <span
              className={
                tel?.buzzer_active === 1
                  ? 'rounded border border-amber-400/60 bg-amber-500/20 px-1.5 py-0.5 text-[10px] font-bold text-amber-200 animate-pulse'
                  : 'rounded border border-slate-800 bg-slate-900 px-1.5 py-0.5 text-[10px] text-slate-400'
              }
              title="Obstacle alarm buzzer on Arduino A4 (PC1)"
            >
              {tel?.buzzer_active === 1 ? 'BUZZER A4: BEEPING' : 'BUZZER A4: STANDBY'}
            </span>
            <span
              className={
                tel?.obstacle_detected === 1
                  ? 'font-bold text-red-300 tabular-nums'
                  : tel?.ultra_ok === 1
                    ? 'font-semibold text-cyan-300 tabular-nums'
                    : 'text-slate-500'
              }
            >
              {tel?.ultra_ok === 1 && tel.obstacle_cm !== null
                ? `${fmtNum(tel.obstacle_cm, 1, ' cm')} (stop ≤ ${obsThresholdCm} cm)${tel.obstacle_detected === 1 ? ' — BLOCKED' : ' — CLEAR'}`
                : `No echo (stop ≤ ${obsThresholdCm} cm)`}
            </span>
          </div>
        </div>
        <div className="relative h-2 w-full overflow-hidden rounded-full bg-slate-900 ring-1 ring-slate-800">
          {/* Danger stop zone shading */}
          <div
            className="absolute top-0 bottom-0 left-0 bg-red-500/20 border-r border-red-400/70"
            style={{ width: `${threshPct}%` }}
          />
          {tel?.ultra_ok === 1 && tel.obstacle_cm !== null && (
            <div
              className={`absolute top-0 bottom-0 left-0 rounded-full transition-all duration-75 ${
                tel.obstacle_detected === 1 ? 'bg-red-500' : 'bg-cyan-400'
              }`}
              style={{ width: `${obsPct}%` }}
            />
          )}
        </div>
      </div>

      {/* Compact telemetry summary strip under schematic */}
      <div className="grid grid-cols-2 gap-2 sm:grid-cols-4">
        <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-1.5">
          <div className="text-[10px] tracking-wider text-slate-400 uppercase">Line Error</div>
          <div className="font-mono text-sm font-semibold text-cyan-300 tabular-nums">
            {fmtNum(tel?.error, 2)}
          </div>
        </div>
        <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-1.5">
          <div className="text-[10px] tracking-wider text-slate-400 uppercase">PD Correction</div>
          <div className="font-mono text-sm font-semibold text-amber-300 tabular-nums">
            {fmtNum(tel?.correction, 2)}
          </div>
        </div>
        <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-1.5">
          <div className="text-[10px] tracking-wider text-slate-400 uppercase">Left Actual PWM</div>
          <div className="font-mono text-sm font-semibold text-emerald-300 tabular-nums">
            {fmtNum(tel?.left_pwm, 1, '%')}
          </div>
        </div>
        <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-1.5">
          <div className="text-[10px] tracking-wider text-slate-400 uppercase">Right Actual PWM</div>
          <div className="font-mono text-sm font-semibold text-sky-300 tabular-nums">
            {fmtNum(tel?.right_pwm, 1, '%')}
          </div>
        </div>
      </div>
    </Panel>
  );
}

function renderSchematic(
  ctx: CanvasRenderingContext2D,
  w: number,
  h: number,
  now: number,
  phase: { left: number; right: number; lastTs: number },
) {
  const dt = Math.min(0.1, Math.max(0.001, (now - phase.lastTs) / 1000));
  phase.lastTs = now;

  const snap = robotStore.getLatestSnapshotMutable();
  const tel = snap?.telemetry;
  const der = snap?.derived;
  const isLive =
    snap?.source_mode === 'simulator' ||
    snap?.connection.state === 'CONNECTED';

  const leftPwm = isLive && tel?.left_pwm != null ? tel.left_pwm : 0;
  const rightPwm = isLive && tel?.right_pwm != null ? tel.right_pwm : 0;
  const leftRpm = isLive && der?.left_rpm_signed != null ? der.left_rpm_signed : null;
  const rightRpm = isLive && der?.right_rpm_signed != null ? der.right_rpm_signed : null;

  // Wheel rotation speed derived purely from actual RPM if available, else actual PWM
  const leftOmega = leftRpm !== null ? (leftRpm / 60) * 14 : (leftPwm / 100) * 12;
  const rightOmega = rightRpm !== null ? (rightRpm / 60) * 14 : (rightPwm / 100) * 12;
  phase.left = (phase.left + leftOmega * dt * 24) % 16;
  phase.right = (phase.right + rightOmega * dt * 24) % 16;

  // Background engineering grid
  ctx.fillStyle = '#070b12';
  ctx.fillRect(0, 0, w, h);

  ctx.strokeStyle = 'rgba(30, 41, 59, 0.45)';
  ctx.lineWidth = 1;
  const grid = 24;
  for (let x = (w / 2) % grid; x < w; x += grid) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, h);
    ctx.stroke();
  }
  for (let y = (h / 2) % grid; y < h; y += grid) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(w, y);
    ctx.stroke();
  }

  const cx = w * 0.5;
  const cy = h * 0.53;

  // Virtual reference black line drawn beneath sensor bar according to actual telemetry error!
  const sensors = tel?.sensors;
  const err = tel?.error;
  const cnt = tel?.sensor_count ?? 0;
  const sensorBarY = cy - 78;
  const barHalfW = 72;

  if (sensors && cnt > 0 && err !== null && err !== undefined && isLive) {
    // err in [-7, +7] maps linearly across [-barHalfW, +barHalfW]
    const lineX = cx + (err / 7) * (barHalfW - 8);
    ctx.save();
    ctx.strokeStyle = 'rgba(245, 158, 11, 0.22)';
    ctx.lineWidth = 18;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(lineX, 16);
    ctx.quadraticCurveTo(lineX, sensorBarY, cx + (err / 7) * 20, h - 18);
    ctx.stroke();

    ctx.strokeStyle = '#f59e0b';
    ctx.lineWidth = 3;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.moveTo(lineX, 16);
    ctx.lineTo(lineX, sensorBarY + 24);
    ctx.stroke();
    ctx.restore();
  } else if (isLive && cnt === 0) {
    ctx.fillStyle = 'rgba(239, 68, 68, 0.14)';
    ctx.fillRect(cx - 88, 18, 176, 22);
    ctx.fillStyle = '#fca5a5';
    ctx.font = '600 11px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText('LINE LOST (0/8 BLACK)', cx, 33);
  }

  // Slight visual yaw tilt reflecting current turning differential from telemetry
  const diffPwm = leftPwm - rightPwm;
  const tiltRad = Math.max(-0.22, Math.min(0.22, (diffPwm / 120) * 0.22));

  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(tiltRad);

  // Turning arc indicator above robot
  if (Math.abs(diffPwm) >= 5 && isLive) {
    const turnRight = diffPwm > 0;
    ctx.save();
    ctx.strokeStyle = '#22d3ee';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    if (turnRight) {
      ctx.arc(0, -34, 86, -Math.PI * 0.68, -Math.PI * 0.32, false);
    } else {
      ctx.arc(0, -34, 86, -Math.PI * 0.68, -Math.PI * 0.32, false);
    }
    ctx.stroke();

    // Arrowhead at turn direction end
    const ang = turnRight ? -Math.PI * 0.32 : -Math.PI * 0.68;
    const ax = 86 * Math.cos(ang);
    const ay = -34 + 86 * Math.sin(ang);
    ctx.fillStyle = '#22d3ee';
    ctx.beginPath();
    ctx.arc(ax, ay, 4, 0, Math.PI * 2);
    ctx.fill();

    ctx.font = '600 11px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    const rState = tel?.robot_state;
    const label =
      rState === 'SHARP_TURN_90_L'
        ? '↺ 90° PIVOT LEFT'
        : rState === 'SHARP_TURN_90_R'
          ? '90° PIVOT RIGHT ↻'
          : turnRight
            ? 'TURNING RIGHT ↻'
            : '↺ TURNING LEFT';
    ctx.fillText(label, 0, -128);
    ctx.restore();
  } else if (isLive && leftPwm < -1 && rightPwm < -1) {
    ctx.fillStyle = '#fbbf24';
    ctx.font = '700 11px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText('▼ REVERSING', 0, -122);
  } else if (isLive && (Math.abs(leftPwm) >= 1 || Math.abs(rightPwm) >= 1)) {
    ctx.fillStyle = '#34d399';
    ctx.font = '600 11px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText('STRAIGHT TRACKING ↑', 0, -122);
  }

  // Chassis body (STM32 NUCLEO + L298N top-down plate)
  ctx.fillStyle = '#111a2b';
  ctx.strokeStyle = '#334155';
  ctx.lineWidth = 2;
  roundRect(ctx, -46, -64, 92, 134, 12);
  ctx.fill();
  ctx.stroke();

  // Front IR Sensor Bar (RLS08)
  ctx.fillStyle = '#0f172a';
  ctx.strokeStyle = '#475569';
  ctx.lineWidth = 1.5;
  roundRect(ctx, -74, -84, 148, 22, 5);
  ctx.fill();
  ctx.stroke();

  // Draw 8 individual IR LEDs on schematic bar (numbered 1..8)
  for (let i = 0; i < 8; i++) {
    const sx = -63 + i * 18;
    const active = sensors ? sensors[i] === 1 : null;
    ctx.fillStyle =
      active === null
        ? '#334155'
        : active
          ? '#34d399' // Light ON / Black detected
          : '#1e293b'; // Light OFF / White detected
    ctx.strokeStyle = active ? '#6ee7b7' : '#475569';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(sx - 5.5, -79, 11, 13, 2);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = active ? '#052e16' : '#94a3b8';
    ctx.font = '700 8px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText(String(i + 1), sx, -70);
  }

  if (sensors) {
    const onNums = sensors
      .map((v, idx) => (v === 1 ? String(idx + 1) : null))
      .filter((x): x is string => x !== null);
    ctx.fillStyle = onNums.length > 0 ? '#34d399' : '#f87171';
    ctx.font = '600 9px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText(`LIGHTS ON: ${onNums.length > 0 ? onNums.join(',') : 'NONE'}`, 0, -91);
  }

  // Front Ultrasonic Sensor Radar Cone (TRIG=PB0/A3, ECHO=PA4/A2)
  if (isLive && tel?.ultra_ok === 1 && tel.obstacle_cm !== null) {
    const blocked = tel.obstacle_detected === 1;
    ctx.save();
    ctx.strokeStyle = blocked ? 'rgba(239, 68, 68, 0.85)' : 'rgba(34, 211, 238, 0.45)';
    ctx.fillStyle = blocked ? 'rgba(239, 68, 68, 0.16)' : 'rgba(34, 211, 238, 0.06)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(0, -86);
    ctx.arc(0, -86, 36, -Math.PI * 0.68, -Math.PI * 0.32, false);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = blocked ? '#fca5a5' : '#67e8f9';
    ctx.font = '700 9px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText(`${blocked ? 'OBS ' : ''}${tel.obstacle_cm.toFixed(1)}cm`, 0, -106);
    ctx.restore();
  } else {
    ctx.save();
    ctx.strokeStyle = 'rgba(100, 116, 139, 0.35)';
    ctx.setLineDash([3, 3]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(0, -86, 28, -Math.PI * 0.66, -Math.PI * 0.34, false);
    ctx.stroke();
    ctx.restore();
  }

  // Nucleo G474RE silkscreen inner detail
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.3)';
  ctx.lineWidth = 1;
  roundRect(ctx, -26, -30, 52, 68, 4);
  ctx.stroke();
  ctx.fillStyle = '#64748b';
  ctx.font = '600 9px "JetBrains Mono", monospace';
  ctx.textAlign = 'center';
  ctx.fillText('STM32G474', 0, -4);
  ctx.fillText('ESP32-C3', 0, 10);

  // Rear castor dot
  ctx.fillStyle = '#334155';
  ctx.beginPath();
  ctx.arc(0, 52, 7, 0, Math.PI * 2);
  ctx.fill();

  // Left Wheel & Right Wheel
  drawWheel(ctx, -64, 10, 22, 58, phase.left, leftPwm, 'L', tel?.left_dir ?? null);
  drawWheel(ctx, 42, 10, 22, 58, phase.right, rightPwm, 'R', tel?.right_dir ?? null);

  ctx.restore();

  // Left & Right callout badges outside rotated chassis
  drawWheelCallout(ctx, 16, h * 0.56, 'LEFT MOTOR (PA7)', leftPwm, leftRpm, tel?.left_dir ?? null, '#34d399');
  drawWheelCallout(ctx, w - 16, h * 0.56, 'RIGHT MOTOR (PB10)', rightPwm, rightRpm, tel?.right_dir ?? null, '#38bdf8', true);

  // Small heading compass in top-right
  if (der) {
    const compX = w - 42;
    const compY = 42;
    ctx.save();
    ctx.translate(compX, compY);
    ctx.strokeStyle = '#334155';
    ctx.fillStyle = '#0b111c';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(0, 0, 24, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    const rad = ((der.heading_deg_est - 90) * Math.PI) / 180;
    ctx.strokeStyle = '#22d3ee';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(Math.cos(rad) * 18, Math.sin(rad) * 18);
    ctx.stroke();

    ctx.fillStyle = '#94a3b8';
    ctx.font = '600 8px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText('EST', 0, 15);
    ctx.restore();
  }
}

function drawWheel(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  w: number,
  h: number,
  phaseOffset: number,
  pwm: number,
  _label: string,
  dir: string | null,
) {
  ctx.save();
  ctx.fillStyle = '#090d14';
  ctx.strokeStyle =
    dir === 'FORWARD' ? '#10b981' : dir === 'REVERSE' ? '#f59e0b' : '#475569';
  ctx.lineWidth = 2;
  roundRect(ctx, x, y, w, h, 4);
  ctx.fill();
  ctx.stroke();

  // Animated tread lines clipped to wheel rectangle
  ctx.beginPath();
  roundRect(ctx, x + 2, y + 2, w - 4, h - 4, 3);
  ctx.clip();

  const step = 12;
  const shift = ((phaseOffset % step) + step) % step;
  ctx.strokeStyle = Math.abs(pwm) >= 1 ? 'rgba(148, 163, 184, 0.7)' : 'rgba(71, 85, 105, 0.45)';
  ctx.lineWidth = 2;
  for (let ty = y - step + shift; ty < y + h + step; ty += step) {
    ctx.beginPath();
    ctx.moveTo(x + 3, ty);
    ctx.lineTo(x + w - 3, ty);
    ctx.stroke();
  }
  ctx.restore();

  // Motion direction chevron beside wheel
  if (Math.abs(pwm) >= 1) {
    const up = pwm > 0;
    const arrowX = x < 0 ? x - 10 : x + w + 10;
    const arrowY = y + h / 2;
    ctx.fillStyle = up ? '#34d399' : '#fbbf24';
    ctx.beginPath();
    if (up) {
      ctx.moveTo(arrowX, arrowY - 12);
      ctx.lineTo(arrowX - 5, arrowY - 3);
      ctx.lineTo(arrowX + 5, arrowY - 3);
    } else {
      ctx.moveTo(arrowX, arrowY + 12);
      ctx.lineTo(arrowX - 5, arrowY + 3);
      ctx.lineTo(arrowX + 5, arrowY + 3);
    }
    ctx.closePath();
    ctx.fill();
  }
}

function drawWheelCallout(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  title: string,
  pwm: number,
  rpm: number | null,
  dir: string | null,
  accent: string,
  alignRight = false,
) {
  ctx.save();
  ctx.textAlign = alignRight ? 'right' : 'left';
  ctx.fillStyle = '#94a3b8';
  ctx.font = '600 9px "JetBrains Mono", monospace';
  ctx.fillText(title, x, y - 16);
  ctx.fillStyle = accent;
  ctx.font = '700 13px "JetBrains Mono", monospace';
  ctx.fillText(`PWM ${pwm.toFixed(1)}%`, x, y);
  ctx.fillStyle = '#cbd5e1';
  ctx.font = '500 11px "JetBrains Mono", monospace';
  ctx.fillText(`RPM ${rpm !== null ? rpm.toFixed(1) : '—'} • ${dir ?? '—'}`, x, y + 16);
  ctx.restore();
}

function roundRect(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  w: number,
  h: number,
  r: number,
) {
  ctx.beginPath();
  ctx.roundRect(x, y, w, h, r);
}
