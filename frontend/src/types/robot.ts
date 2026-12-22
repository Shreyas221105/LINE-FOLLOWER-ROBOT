export type SourceMode = 'hardware' | 'simulator';

export type ConnectionState =
  | 'DISCONNECTED'
  | 'PORT_OPEN_NO_DATA'
  | 'CONNECTED'
  | 'STALE'
  | 'ERROR'
  | 'SIMULATOR';

export type MotorDir = 'FORWARD' | 'REVERSE' | 'STOP' | null;

export interface ConnectionInfo {
  state: ConnectionState;
  detail: string;
  serial_port: string;
  baud_rate: number;
  port_exists: boolean;
  port_is_symlink: boolean;
  port_target: string | null;
  port_open: boolean;
  protocol: 'v1_json' | 'legacy_text' | null;
  firmware: Record<string, unknown>;
  last_telemetry_wall_ms: number | null;
  telemetry_age_ms: number | null;
  telemetry_hz: number;
  comm_errors: number;
  malformed_lines: number;
  reconnect_attempts: number;
}

export interface TelemetryData {
  version: number | null;
  sequence: number | null;
  timestamp_ms: number | null;
  mode: string | null;
  running: number | null;
  arming: number | null;
  sensors: number[] | null;
  sensor_count: number | null;
  error: number | null;
  previous_error: number | null;
  delta_error: number | null;
  kp: number | null;
  kd: number | null;
  p_term: number | null;
  d_term: number | null;
  correction: number | null;
  base_speed: number | null;
  left_req: number | null;
  right_req: number | null;
  left_pwm: number | null;
  right_pwm: number | null;
  left_dir: MotorDir;
  right_dir: MotorDir;
  left_enc: number | null;
  right_enc: number | null;
  sat_l: number | null;
  sat_r: number | null;
  obstacle_cm: number | null;
  obstacle_detected: number | null;
  ultra_ok: number | null;
  buzzer_active: number | null;
  robot_state: string | null;
}

export interface DerivedMetrics {
  pulses_per_rev: number;
  wheel_diameter_mm: number;
  left_rpm: number | null;
  right_rpm: number | null;
  left_rpm_signed: number | null;
  right_rpm_signed: number | null;
  rpm_diff: number | null;
  left_speed_mm_s: number | null;
  right_speed_mm_s: number | null;
  left_dist_mm: number | null;
  right_dist_mm: number | null;
  wheel_sync_status:
    | 'STOPPED'
    | 'SYNCHRONIZED'
    | 'DIFFERENTIAL_TURN'
    | 'ASYMMETRIC_DRIFT'
    | 'STALL_SUSPECTED'
    | 'STARTING'
    | 'WAITING_ENCODERS'
    | 'UNKNOWN';
  pwm_diff_pct: number | null;
  telemetry_hz: number;
  oscillation_detected: boolean;
  error_zero_crossings_2s: number;
  line_centered: boolean | null;
  line_lost: boolean | null;
  intersection_detected: boolean | null;
  heading_deg_est: number;
  x_mm_est: number;
  y_mm_est: number;
  total_distance_mm?: number;
  obstacle_x_mm_est?: number | null;
  obstacle_y_mm_est?: number | null;
  schematic_odometry: boolean;
  legacy_pd_estimated?: boolean;
  encoder_note: string;
}

export interface PathPoint {
  id: number;
  wall_ms: number;
  robot_ts_ms: number | null;
  sequence: number | null;
  event_mark: string;
  mark_label: string;
  robot_x_mm: number;
  robot_y_mm: number;
  heading_deg: number;
  distance_mm: number;
  robot_state: string | null;
  mode: string | null;
  left_enc: number | null;
  right_enc: number | null;
  left_pwm: number | null;
  right_pwm: number | null;
  obstacle_detected: number;
  obstacle_cm: number | null;
  obstacle_x_mm: number | null;
  obstacle_y_mm: number | null;
}

export interface ObstacleMarker {
  id: number;
  wall_ms: number;
  robot_ts_ms: number | null;
  robot_x_mm: number;
  robot_y_mm: number;
  heading_deg: number;
  obstacle_cm: number | null;
  obstacle_x_mm: number | null;
  obstacle_y_mm: number | null;
  robot_state: string | null;
  label: string;
}

export interface PathStateSummary {
  version: number;
  point_count: number;
  obstacle_count: number;
  total_distance_mm: number;
  recent_points: PathPoint[];
  recent_obstacles: ObstacleMarker[];
}

export interface PendingParam {
  requested: number;
  sent_at_ms: number;
  status: 'pending' | 'timeout' | 'rejected';
}

export interface ParamsState {
  confirmed: Record<string, number | null>;
  pending: Record<string, PendingParam>;
  confirmed_at_ms: number | null;
}

export interface RecordingState {
  active: boolean;
  started_ms: number | null;
  recorded_count: number;
  history_count: number;
}

export interface RobotEvent {
  id: number;
  wall_ms: number;
  robot_ts_ms: number | null;
  category: string;
  severity: 'INFO' | 'WARN' | 'ERROR' | 'CRITICAL' | string;
  source_mode: SourceMode;
  message: string;
  details: Record<string, unknown>;
}

export interface RobotSnapshot {
  type: 'snapshot';
  server_wall_ms: number;
  source_mode: SourceMode;
  connection: ConnectionInfo;
  telemetry: TelemetryData;
  derived: DerivedMetrics;
  params: ParamsState;
  recording: RecordingState;
  path?: PathStateSummary;
  recent_events: RobotEvent[];
}

export interface HistorySample {
  wall_ms: number;
  robot_ts_ms: number | null;
  sequence: number | null;
  mode: string | null;
  running: number | null;
  robot_state: string | null;
  sensors: number[] | null;
  sensor_count: number | null;
  error: number | null;
  previous_error: number | null;
  delta_error: number | null;
  kp: number | null;
  kd: number | null;
  p_term: number | null;
  d_term: number | null;
  correction: number | null;
  base_speed: number | null;
  left_req: number | null;
  right_req: number | null;
  left_pwm: number | null;
  right_pwm: number | null;
  left_dir: MotorDir;
  right_dir: MotorDir;
  left_enc: number | null;
  right_enc: number | null;
  obstacle_cm: number | null;
  obstacle_detected: number | null;
  left_rpm: number | null;
  right_rpm: number | null;
}

export interface ParamSpec {
  key: string;
  fw_key: string;
  label: string;
  unit: string;
  min_val: number;
  max_val: number;
  step: number;
  default: number;
  kind: 'float' | 'int' | 'bool';
  description: string;
}

export interface HardwareSpec {
  mcu: string;
  ble_bridge: string;
  ir_array: string;
  ir_pins: string[];
  ir_weights: number[];
  left_motor: { in1: string; in2: string; pwm: string };
  right_motor: { in3: string; in4: string; pwm: string };
  encoders: { left: string; right: string; ppr: number; wheel_mm: number };
  ultrasonic?: { trig: string; echo: string };
  buzzer?: { signal: string; gnd: string; power: string };
  control_loop: {
    period_ms: number;
    frequency_hz: number;
    equation: string;
    derivative_note: string;
    steering_sign: string;
    obstacle_sensor: boolean;
  };
}

export interface PortInfo {
  path: string;
  exists: boolean;
  is_symlink: boolean;
  target: string | null;
  status: string;
  kind: string;
}
