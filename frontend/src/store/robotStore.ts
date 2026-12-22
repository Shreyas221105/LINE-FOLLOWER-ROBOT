import { useSyncExternalStore } from 'react';
import type {
  HardwareSpec,
  HistorySample,
  ObstacleMarker,
  ParamSpec,
  PathPoint,
  RobotEvent,
  RobotSnapshot,
} from '../types/robot';

const API_BASE = (import.meta.env.VITE_API_BASE as string | undefined) || '';

function resolveWsUrl(): string {
  const envWs = import.meta.env.VITE_WS_URL as string | undefined;
  if (envWs) return envWs;
  if (window.location.port === '5173') {
    return `${window.location.protocol === 'https:' ? 'wss' : 'ws'}://${window.location.hostname}:8765/ws`;
  }
  return `${window.location.protocol === 'https:' ? 'wss' : 'ws'}://${window.location.host}/ws`;
}

export function apiUrl(path: string): string {
  if (API_BASE) return `${API_BASE}${path}`;
  if (window.location.port === '5173') return `http://${window.location.hostname}:8765${path}`;
  return path;
}

const MAX_HISTORY = 4500;
const MAX_EVENTS = 1000;
const MAX_PATH_POINTS = 8000;
const MAX_PATH_OBSTACLES = 500;

export interface StateTimelineEntry {
  wall_ms: number;
  state: string;
  duration_ms: number | null;
}

class RobotStore {
  public snapshot: RobotSnapshot | null = null;
  public hardwareSpec: HardwareSpec | null = null;
  public paramSpecs: Record<string, ParamSpec> = {};
  public wsConnected = false;
  public lastCommandError: string | null = null;

  // High-frequency ring buffer kept out of React reconciliation for Canvas & uPlot
  public history: HistorySample[] = [];
  public events: RobotEvent[] = [];
  public pathPoints: PathPoint[] = [];
  public pathObstacles: ObstacleMarker[] = [];
  public pathVersion = 0;
  public backendPathSupported: boolean | null = null;
  public stateTimeline: StateTimelineEntry[] = [];
  public chartsPaused = false;

  private ws: WebSocket | null = null;
  private reconnectTimer: number | null = null;
  private reconnectAttempt = 0;
  private snapshotListeners = new Set<() => void>();
  private historyListeners = new Set<() => void>();
  private eventListeners = new Set<() => void>();
  private pathListeners = new Set<() => void>();
  private lastSnapshotVersion = 0;
  private lastHistoryVersion = 0;
  private lastEventVersion = 0;
  private lastPathVersion = 0;
  private lastTelemetryWallMsSeen: number | null = null;
  private latestSnapshotRef: RobotSnapshot | null = null;
  private started = false;
  private fetchingServerPath = false;
  private localOriginOffset = { x: 0, y: 0 };
  private localDistMm = 0;
  private localPrevObsDet: number | null = null;
  private localLastState: string | null = null;
  private localNextPtId = 1;
  private localNextObsId = 1;

  public start(): void {
    if (this.started) return;
    this.started = true;
    this.connectWs();
  }

  public getLatestSnapshotMutable(): RobotSnapshot | null {
    return this.latestSnapshotRef;
  }

  private connectWs(): void {
    if (this.ws && (this.ws.readyState === WebSocket.OPEN || this.ws.readyState === WebSocket.CONNECTING)) {
      return;
    }
    const url = resolveWsUrl();
    const ws = new WebSocket(url);
    this.ws = ws;

    ws.onopen = () => {
      this.wsConnected = true;
      this.reconnectAttempt = 0;
      this.lastCommandError = null;
      this.notifySnapshot();
    };

    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data as string);
        if (msg.type === 'init') {
          this.hardwareSpec = msg.hardware ?? null;
          this.paramSpecs = msg.params ?? {};
          if (Array.isArray(msg.history)) {
            this.history = msg.history.slice(-MAX_HISTORY);
            this.notifyHistory();
          }
          if (Array.isArray(msg.events)) {
            this.events = msg.events.slice(-MAX_EVENTS);
            this.notifyEvents();
          }
          if (typeof msg.path_version === 'number') {
            this.pathVersion = msg.path_version;
          }
          if (Array.isArray(msg.path_points)) {
            this.pathPoints = msg.path_points.slice(-MAX_PATH_POINTS);
          }
          if (Array.isArray(msg.path_obstacles)) {
            this.pathObstacles = msg.path_obstacles.slice(-MAX_PATH_OBSTACLES);
          }
          this.notifyPath();
          if (msg.snapshot) {
            this.applySnapshot(msg.snapshot as RobotSnapshot, false);
          }
        } else if (msg.type === 'snapshot') {
          this.applySnapshot(msg as RobotSnapshot, true);
        } else if (msg.type === 'cmd_ack' && !msg.ok) {
          this.lastCommandError = msg.error || 'Command failed';
          this.notifySnapshot();
        }
      } catch {
        // Ignore malformed frame
      }
    };

    ws.onclose = () => {
      this.wsConnected = false;
      this.ws = null;
      this.notifySnapshot();
      this.scheduleReconnect();
    };

    ws.onerror = () => {
      this.wsConnected = false;
      this.notifySnapshot();
    };
  }

  private scheduleReconnect(): void {
    if (this.reconnectTimer !== null) return;
    const delay = Math.min(3000, 300 + this.reconnectAttempt * 400);
    this.reconnectAttempt += 1;
    this.reconnectTimer = window.setTimeout(() => {
      this.reconnectTimer = null;
      this.connectWs();
    }, delay);
  }

  private applySnapshot(snap: RobotSnapshot, pushHistory: boolean): void {
    const prevState = this.snapshot?.telemetry.robot_state ?? null;
    this.snapshot = snap;
    this.latestSnapshotRef = snap;

    const curState = snap.telemetry.robot_state;
    if (curState && curState !== prevState) {
      const now = snap.server_wall_ms;
      if (this.stateTimeline.length > 0) {
        const last = this.stateTimeline[this.stateTimeline.length - 1];
        last.duration_ms = Math.max(0, now - last.wall_ms);
      }
      this.stateTimeline.push({ wall_ms: now, state: curState, duration_ms: null });
      if (this.stateTimeline.length > 120) {
        this.stateTimeline.shift();
      }
    }

    // Merge recent events cleanly by ID
    if (Array.isArray(snap.recent_events) && snap.recent_events.length > 0) {
      const existingMaxId = this.events.length > 0 ? this.events[this.events.length - 1].id : 0;
      let added = false;
      for (const ev of snap.recent_events) {
        if (ev.id > existingMaxId) {
          this.events.push(ev);
          added = true;
        }
      }
      if (this.events.length > MAX_EVENTS) {
        this.events.splice(0, this.events.length - MAX_EVENTS);
      }
      if (added) {
        this.notifyEvents();
      }
    }

    // Merge incremental path points and obstacle markers by ID (or client-side fallback if backend is outdated)
    if (snap.path) {
      this.backendPathSupported = true;
      let pathChanged = false;
      if (snap.path.version !== this.pathVersion) {
        this.pathVersion = snap.path.version;
        this.pathPoints = [];
        this.pathObstacles = [];
        pathChanged = true;
      }
      if (this.pathPoints.length === 0 && snap.path.point_count > snap.path.recent_points.length) {
        void this.fetchFullServerPath();
      }
      if (Array.isArray(snap.path.recent_points) && snap.path.recent_points.length > 0) {
        const maxPtId = this.pathPoints.length > 0 ? this.pathPoints[this.pathPoints.length - 1].id : 0;
        for (const pt of snap.path.recent_points) {
          if (pt.id > maxPtId) {
            this.pathPoints.push(pt);
            pathChanged = true;
          }
        }
        if (this.pathPoints.length > MAX_PATH_POINTS) {
          this.pathPoints.splice(0, this.pathPoints.length - MAX_PATH_POINTS);
        }
      }
      if (Array.isArray(snap.path.recent_obstacles) && snap.path.recent_obstacles.length > 0) {
        const maxObsId =
          this.pathObstacles.length > 0 ? this.pathObstacles[this.pathObstacles.length - 1].id : 0;
        for (const obs of snap.path.recent_obstacles) {
          if (obs.id > maxObsId) {
            this.pathObstacles.push(obs);
            pathChanged = true;
          }
        }
        if (this.pathObstacles.length > MAX_PATH_OBSTACLES) {
          this.pathObstacles.splice(0, this.pathObstacles.length - MAX_PATH_OBSTACLES);
        }
      }
      if (pathChanged) {
        this.notifyPath();
      }
    } else if (snap.derived) {
      this.backendPathSupported = false;
      this.recordFallbackPathSample(snap);
    }

    // Push telemetry sample into ring buffer without triggering full React tree render on charts
    const telemWallMs = snap.connection.last_telemetry_wall_ms;
    const hasTelemetry = snap.telemetry.timestamp_ms !== null || telemWallMs !== null;
    if (pushHistory && hasTelemetry) {
      const last = this.history[this.history.length - 1];
      const isNewFrame =
        !last ||
        (snap.telemetry.sequence !== null && last.sequence !== snap.telemetry.sequence) ||
        (snap.telemetry.timestamp_ms !== null && last.robot_ts_ms !== snap.telemetry.timestamp_ms) ||
        (telemWallMs !== null && telemWallMs !== this.lastTelemetryWallMsSeen);
      if (isNewFrame) {
        this.lastTelemetryWallMsSeen = telemWallMs;
        this.history.push({
          wall_ms: snap.server_wall_ms,
          robot_ts_ms: snap.telemetry.timestamp_ms,
          sequence: snap.telemetry.sequence,
          mode: snap.telemetry.mode,
          running: snap.telemetry.running,
          robot_state: snap.telemetry.robot_state,
          sensors: snap.telemetry.sensors,
          sensor_count: snap.telemetry.sensor_count,
          error: snap.telemetry.error,
          previous_error: snap.telemetry.previous_error,
          delta_error: snap.telemetry.delta_error,
          kp: snap.telemetry.kp,
          kd: snap.telemetry.kd,
          p_term: snap.telemetry.p_term,
          d_term: snap.telemetry.d_term,
          correction: snap.telemetry.correction,
          base_speed: snap.telemetry.base_speed,
          left_req: snap.telemetry.left_req,
          right_req: snap.telemetry.right_req,
          left_pwm: snap.telemetry.left_pwm,
          right_pwm: snap.telemetry.right_pwm,
          left_dir: snap.telemetry.left_dir,
          right_dir: snap.telemetry.right_dir,
          left_enc: snap.telemetry.left_enc,
          right_enc: snap.telemetry.right_enc,
          obstacle_cm: snap.telemetry.obstacle_cm,
          obstacle_detected: snap.telemetry.obstacle_detected,
          left_rpm: snap.derived.left_rpm,
          right_rpm: snap.derived.right_rpm,
        });
        if (this.history.length > MAX_HISTORY) {
          this.history.shift();
        }
        this.notifyHistory();
      }
    }

    this.notifySnapshot();
  }

  public clearLocalHistory(): void {
    this.history = [];
    this.notifyHistory();
  }

  public clearLocalEvents(): void {
    this.events = [];
    this.notifyEvents();
  }

  public setChartsPaused(paused: boolean): void {
    this.chartsPaused = paused;
    this.notifyHistory();
  }

  public async sendCommand(command: string): Promise<void> {
    this.lastCommandError = null;
    if (this.ws && this.ws.readyState === WebSocket.OPEN && command !== 'ESTOP') {
      this.ws.send(JSON.stringify({ action: 'command', id: `${Date.now()}`, command }));
      return;
    }
    const resp = await fetch(apiUrl('/api/command'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ command }),
    });
    if (!resp.ok) {
      const data = await resp.json().catch(() => ({}));
      const msg = data.detail || `Command '${command}' failed (${resp.status})`;
      this.lastCommandError = msg;
      this.notifySnapshot();
      throw new Error(msg);
    }
  }

  public async sendParams(values: Record<string, number>): Promise<void> {
    this.lastCommandError = null;
    const resp = await fetch(apiUrl('/api/params'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ values }),
    });
    if (!resp.ok) {
      const data = await resp.json().catch(() => ({}));
      const msg = data.detail || `Parameter update failed (${resp.status})`;
      this.lastCommandError = msg;
      this.notifySnapshot();
      throw new Error(msg);
    }
  }

  public async resetParams(): Promise<void> {
    const resp = await fetch(apiUrl('/api/params/reset'), { method: 'POST' });
    if (!resp.ok) {
      const data = await resp.json().catch(() => ({}));
      const msg = data.detail || 'Reset failed';
      this.lastCommandError = msg;
      this.notifySnapshot();
      throw new Error(msg);
    }
  }

  public async switchMode(sourceMode: 'hardware' | 'simulator'): Promise<void> {
    const resp = await fetch(apiUrl('/api/mode'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ source_mode: sourceMode }),
    });
    if (resp.ok) {
      const snap = (await resp.json()) as RobotSnapshot;
      this.history = [];
      this.stateTimeline = [];
      this.pathPoints = [];
      this.pathObstacles = [];
      this.pathVersion = snap.path?.version ?? this.pathVersion + 1;
      this.applySnapshot(snap, false);
      this.notifyHistory();
      this.notifyPath();
    }
  }

  public async configureSerial(port: string, baudRate = 115200): Promise<void> {
    const resp = await fetch(apiUrl('/api/serial/config'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ port, baud_rate: baudRate }),
    });
    if (resp.ok) {
      const snap = (await resp.json()) as RobotSnapshot;
      this.applySnapshot(snap, false);
    }
  }

  public async setRecording(enabled: boolean): Promise<void> {
    await fetch(apiUrl('/api/recording'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ enabled }),
    });
  }

  public async clearBackendHistory(): Promise<void> {
    await fetch(apiUrl('/api/history/clear'), { method: 'POST' });
    this.clearLocalHistory();
  }

  public async clearBackendEvents(): Promise<void> {
    await fetch(apiUrl('/api/events/clear'), { method: 'POST' });
    this.clearLocalEvents();
  }

  public async clearPath(): Promise<void> {
    try {
      const resp = await fetch(apiUrl('/api/path/clear'), { method: 'POST' });
      if (resp.ok) {
        const data = await resp.json().catch(() => ({}));
        if (typeof data.path_version === 'number') {
          this.pathVersion = data.path_version;
        }
      }
    } catch {
      // Fall back cleanly if old backend doesn't have /api/path/clear
    }
    const der = this.snapshot?.derived;
    this.localOriginOffset = {
      x: der?.x_mm_est ?? 0,
      y: der?.y_mm_est ?? 0,
    };
    this.localDistMm = 0;
    this.localPrevObsDet = null;
    this.localLastState = null;
    this.localNextPtId = 1;
    this.localNextObsId = 1;
    this.pathPoints = [];
    this.pathObstacles = [];
    this.notifyPath();
  }

  public getEffectivePose(): {
    x_mm: number;
    y_mm: number;
    heading_deg: number;
    total_distance_mm: number;
  } {
    const der = this.snapshot?.derived;
    if (this.backendPathSupported !== false) {
      return {
        x_mm: der?.x_mm_est ?? 0,
        y_mm: der?.y_mm_est ?? 0,
        heading_deg: der?.heading_deg_est ?? 0,
        total_distance_mm: der?.total_distance_mm ?? 0,
      };
    }
    return {
      x_mm: Number(((der?.x_mm_est ?? 0) - this.localOriginOffset.x).toFixed(1)),
      y_mm: Number(((der?.y_mm_est ?? 0) - this.localOriginOffset.y).toFixed(1)),
      heading_deg: der?.heading_deg_est ?? 0,
      total_distance_mm: Number(this.localDistMm.toFixed(1)),
    };
  }

  public async fetchFullServerPath(): Promise<void> {
    if (this.fetchingServerPath) return;
    this.fetchingServerPath = true;
    try {
      const resp = await fetch(apiUrl('/api/path'));
      if (!resp.ok) return;
      const data = await resp.json();
      if (Array.isArray(data.points)) {
        this.pathPoints = data.points.slice(-MAX_PATH_POINTS);
      }
      if (Array.isArray(data.obstacles)) {
        this.pathObstacles = data.obstacles.slice(-MAX_PATH_OBSTACLES);
      }
      if (typeof data.version === 'number') {
        this.pathVersion = data.version;
      }
      this.notifyPath();
    } catch {
      // Ignore transient fetch failure
    } finally {
      this.fetchingServerPath = false;
    }
  }

  private recordFallbackPathSample(snap: RobotSnapshot): void {
    const hasTelem =
      snap.telemetry.timestamp_ms !== null || snap.connection.last_telemetry_wall_ms !== null;
    if (!hasTelem) return;

    const x = Number((snap.derived.x_mm_est - this.localOriginOffset.x).toFixed(1));
    const y = Number((snap.derived.y_mm_est - this.localOriginOffset.y).toFixed(1));
    const hdg = snap.derived.heading_deg_est;
    const tel = snap.telemetry;
    const state = tel.robot_state;
    const obsDet = tel.obstacle_detected === 1 ? 1 : 0;
    const obsCm = tel.ultra_ok === 1 ? tel.obstacle_cm : null;
    const hdgRad = (hdg * Math.PI) / 180;
    const obsRangeMm = 80 + (obsCm !== null ? obsCm * 10 : 150);
    const obsX = obsDet === 1 ? Number((x + obsRangeMm * Math.sin(hdgRad)).toFixed(1)) : null;
    const obsY = obsDet === 1 ? Number((y + obsRangeMm * Math.cos(hdgRad)).toFixed(1)) : null;

    let createdObs: ObstacleMarker | null = null;
    if (obsDet === 1 && this.localPrevObsDet !== 1) {
      const id = this.localNextObsId++;
      createdObs = {
        id,
        wall_ms: snap.server_wall_ms,
        robot_ts_ms: tel.timestamp_ms,
        robot_x_mm: x,
        robot_y_mm: y,
        heading_deg: hdg,
        obstacle_cm: obsCm,
        obstacle_x_mm: obsX,
        obstacle_y_mm: obsY,
        robot_state: state,
        label: `OBS #${id}${obsCm !== null ? ` (${obsCm.toFixed(1)} cm)` : ''}`,
      };
      this.pathObstacles.push(createdObs);
      if (this.pathObstacles.length > MAX_PATH_OBSTACLES) {
        this.pathObstacles.shift();
      }
    }
    this.localPrevObsDet = obsDet;

    const lastPt = this.pathPoints[this.pathPoints.length - 1];
    const stepDist = lastPt ? Math.hypot(x - lastPt.robot_x_mm, y - lastPt.robot_y_mm) : 0;
    const hdgDelta = lastPt ? Math.abs(((hdg - lastPt.heading_deg + 180) % 360 + 360) % 360 - 180) : 0;
    const stateChanged = Boolean(state && state !== this.localLastState);
    this.localLastState = state;

    if (!lastPt || stepDist >= 3.0 || hdgDelta >= 2.0 || stateChanged || createdObs !== null) {
      this.localDistMm += stepDist;
      const pt: PathPoint = {
        id: this.localNextPtId++,
        wall_ms: snap.server_wall_ms,
        robot_ts_ms: tel.timestamp_ms,
        sequence: tel.sequence,
        event_mark: createdObs ? 'OBSTACLE_DETECTED' : !lastPt ? 'START' : stateChanged && state ? state : 'PATH',
        mark_label: createdObs
          ? `${createdObs.label} @ est (${obsX}, ${obsY}) mm`
          : !lastPt
            ? 'Origin (0, 0)'
            : stateChanged && state
              ? state.replace(/_/g, ' ')
              : '',
        robot_x_mm: x,
        robot_y_mm: y,
        heading_deg: hdg,
        distance_mm: Number(this.localDistMm.toFixed(1)),
        robot_state: state,
        mode: tel.mode,
        left_enc: tel.left_enc,
        right_enc: tel.right_enc,
        left_pwm: tel.left_pwm,
        right_pwm: tel.right_pwm,
        obstacle_detected: obsDet,
        obstacle_cm: obsCm,
        obstacle_x_mm: obsX,
        obstacle_y_mm: obsY,
      };
      this.pathPoints.push(pt);
      if (this.pathPoints.length > MAX_PATH_POINTS) {
        this.pathPoints.shift();
      }
      this.notifyPath();
    }
  }

  public async downloadPathCsv(): Promise<void> {
    try {
      const resp = await fetch(apiUrl('/api/export/path.csv'));
      const ctype = resp.headers.get('content-type') || '';
      if (resp.ok && ctype.includes('text/csv')) {
        const csvText = await resp.text();
        this.triggerCsvDownload(csvText, 'robot_path.csv');
        return;
      }
    } catch {
      // Fallback below
    }
    const headers = [
      'point_id',
      'wall_ms',
      'wall_time_iso',
      'robot_ts_ms',
      'sequence',
      'event_mark',
      'mark_label',
      'robot_x_mm',
      'robot_y_mm',
      'heading_deg',
      'distance_mm',
      'robot_state',
      'mode',
      'left_enc',
      'right_enc',
      'left_pwm',
      'right_pwm',
      'obstacle_detected',
      'obstacle_cm',
      'obstacle_x_mm',
      'obstacle_y_mm',
    ];
    const esc = (v: unknown): string => {
      if (v === null || v === undefined) return '';
      const s = String(v);
      return /[",\n]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s;
    };
    const rows = this.pathPoints.map((pt) => [
      pt.id,
      pt.wall_ms,
      new Date(pt.wall_ms).toISOString(),
      pt.robot_ts_ms,
      pt.sequence,
      pt.event_mark,
      pt.mark_label,
      pt.robot_x_mm,
      pt.robot_y_mm,
      pt.heading_deg,
      pt.distance_mm,
      pt.robot_state,
      pt.mode,
      pt.left_enc,
      pt.right_enc,
      pt.left_pwm,
      pt.right_pwm,
      pt.obstacle_detected,
      pt.obstacle_cm,
      pt.obstacle_x_mm,
      pt.obstacle_y_mm,
    ].map(esc).join(','));
    this.triggerCsvDownload([headers.join(','), ...rows].join('\r\n'), 'robot_path.csv');
  }

  private triggerCsvDownload(content: string, filename: string): void {
    const blob = new Blob([content], { type: 'text/csv;charset=utf-8;' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  }

  public subscribeSnapshot = (fn: () => void): (() => void) => {
    this.snapshotListeners.add(fn);
    return () => this.snapshotListeners.delete(fn);
  };

  public subscribeHistory = (fn: () => void): (() => void) => {
    this.historyListeners.add(fn);
    return () => this.historyListeners.delete(fn);
  };

  public subscribeEvents = (fn: () => void): (() => void) => {
    this.eventListeners.add(fn);
    return () => this.eventListeners.delete(fn);
  };

  public subscribePath = (fn: () => void): (() => void) => {
    this.pathListeners.add(fn);
    return () => this.pathListeners.delete(fn);
  };

  public getSnapshotVersion = (): number => this.lastSnapshotVersion;
  public getHistoryVersion = (): number => this.lastHistoryVersion;
  public getEventVersion = (): number => this.lastEventVersion;
  public getPathVersion = (): number => this.lastPathVersion;

  private notifySnapshot(): void {
    this.lastSnapshotVersion += 1;
    this.snapshotListeners.forEach((fn) => fn());
  }

  private notifyHistory(): void {
    this.lastHistoryVersion += 1;
    this.historyListeners.forEach((fn) => fn());
  }

  private notifyEvents(): void {
    this.lastEventVersion += 1;
    this.eventListeners.forEach((fn) => fn());
  }

  private notifyPath(): void {
    this.lastPathVersion += 1;
    this.pathListeners.forEach((fn) => fn());
  }
}

export const robotStore = new RobotStore();

export function useRobotSnapshot(): RobotSnapshot | null {
  useSyncExternalStore(robotStore.subscribeSnapshot, robotStore.getSnapshotVersion);
  return robotStore.snapshot;
}

export function useRobotEvents(): RobotEvent[] {
  useSyncExternalStore(robotStore.subscribeEvents, robotStore.getEventVersion);
  return robotStore.events;
}

export function useRobotPath(): { points: PathPoint[]; obstacles: ObstacleMarker[]; version: number } {
  useSyncExternalStore(robotStore.subscribePath, robotStore.getPathVersion);
  return {
    points: robotStore.pathPoints,
    obstacles: robotStore.pathObstacles,
    version: robotStore.pathVersion,
  };
}

export function useChartsPaused(): boolean {
  useSyncExternalStore(robotStore.subscribeHistory, robotStore.getHistoryVersion);
  return robotStore.chartsPaused;
}
