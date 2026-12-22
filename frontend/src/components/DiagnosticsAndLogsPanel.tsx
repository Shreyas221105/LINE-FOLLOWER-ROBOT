import { useEffect, useMemo, useState } from 'react';
import { CircleDot, Download, RefreshCw, Search, Trash2, Wifi } from 'lucide-react';
import { cn, fmtTime, getConnectionBadge } from '../lib/utils';
import { apiUrl, robotStore, useRobotEvents, useRobotSnapshot } from '../store/robotStore';
import type { PortInfo } from '../types/robot';
import { Panel, StatusPill } from './ui/Panel';

export function DiagnosticsAndLogsPanel() {
  const snap = useRobotSnapshot();
  const events = useRobotEvents();
  const conn = snap?.connection;
  const rec = snap?.recording;

  const [ports, setPorts] = useState<PortInfo[]>([]);
  const [portInput, setPortInput] = useState<string>(conn?.serial_port ?? '/tmp/cu.c3-ble');
  const [baudInput, setBaudInput] = useState<number>(conn?.baud_rate ?? 115200);
  const [categoryFilter, setCategoryFilter] = useState<string>('ALL');
  const [severityFilter, setSeverityFilter] = useState<string>('ALL');
  const [searchText, setSearchText] = useState<string>('');

  const refreshPorts = async () => {
    try {
      const resp = await fetch(apiUrl('/api/ports'));
      if (resp.ok) {
        const data = await resp.json();
        setPorts(data.ports ?? []);
      }
    } catch {
      // Ignore network errors while backend offline
    }
  };

  useEffect(() => {
    void refreshPorts();
  }, []);

  useEffect(() => {
    if (conn?.serial_port) setPortInput(conn.serial_port);
  }, [conn?.serial_port]);

  const filteredEvents = useMemo(() => {
    const q = searchText.trim().toLowerCase();
    return [...events]
      .reverse()
      .filter((ev) => {
        if (categoryFilter !== 'ALL' && ev.category !== categoryFilter) return false;
        if (severityFilter !== 'ALL' && ev.severity !== severityFilter) return false;
        if (q && !ev.message.toLowerCase().includes(q) && !ev.category.toLowerCase().includes(q)) {
          return false;
        }
        return true;
      });
  }, [events, categoryFilter, severityFilter, searchText]);

  const badge = conn ? getConnectionBadge(conn.state) : { label: 'OFFLINE', tone: 'red' as const };
  const hw = robotStore.hardwareSpec;

  return (
    <div className="flex flex-col gap-4">
      {/* Connection & Hardware Diagnostics */}
      <Panel
        title="BLE, ESP32-C3 & STM32 Serial Diagnostics"
        subtitle="Pipeline: STM32 USART1 → ESP32-C3 BLE → c3-ble/connect.py → Virtual PTY → FastAPI → WebSocket"
        badge={<StatusPill tone={badge.tone}>{badge.label}</StatusPill>}
        actions={
          <button
            type="button"
            onClick={() => void refreshPorts()}
            className="inline-flex items-center gap-1 rounded border border-slate-700 bg-slate-900 px-2.5 py-1 text-xs text-slate-200 hover:bg-slate-800"
          >
            <RefreshCw className="h-3.5 w-3.5" />
            Scan Ports
          </button>
        }
      >
        <div className="grid grid-cols-1 gap-4 lg:grid-cols-2">
          {/* Live Link Breakdown */}
          <div className="flex flex-col gap-3">
            <div className="grid grid-cols-2 gap-2 sm:grid-cols-3">
              <DiagTile
                label="WebSocket Bridge"
                value={robotStore.wsConnected ? 'CONNECTED' : 'DISCONNECTED'}
                tone={robotStore.wsConnected ? 'emerald' : 'red'}
              />
              <DiagTile
                label="Serial Port File"
                value={conn?.port_exists ? 'PRESENT' : 'MISSING'}
                tone={conn?.port_exists ? 'emerald' : 'red'}
              />
              <DiagTile
                label="STM32 Link"
                value={conn?.state ?? 'OFFLINE'}
                tone={badge.tone}
              />
              <DiagTile
                label="Telemetry Rate"
                value={conn ? `${conn.telemetry_hz.toFixed(1)} Hz` : '0.0 Hz'}
                tone="cyan"
              />
              <DiagTile
                label="Last Packet Age"
                value={conn?.telemetry_age_ms !== null && conn?.telemetry_age_ms !== undefined ? `${conn.telemetry_age_ms} ms` : 'Never'}
                tone={conn?.telemetry_age_ms != null && conn.telemetry_age_ms > 1000 ? 'amber' : 'slate'}
              />
              <DiagTile
                label="Protocol Mode"
                value={conn?.protocol ?? 'Unseen'}
                tone="cyan"
              />
              <DiagTile
                label="Comm Errors"
                value={String(conn?.comm_errors ?? 0)}
                tone={(conn?.comm_errors ?? 0) > 0 ? 'red' : 'slate'}
              />
              <DiagTile
                label="Malformed Lines"
                value={String(conn?.malformed_lines ?? 0)}
                tone={(conn?.malformed_lines ?? 0) > 0 ? 'amber' : 'slate'}
              />
              <DiagTile
                label="Reconnect Attempts"
                value={String(conn?.reconnect_attempts ?? 0)}
                tone="slate"
              />
            </div>

            <div className="rounded border border-slate-800/90 bg-[#0b111c] p-2.5 font-mono text-xs text-slate-300">
              <div className="flex items-center gap-2 text-slate-400">
                <Wifi className="h-3.5 w-3.5 text-cyan-400" />
                <span>Status Detail:</span>
              </div>
              <div className="mt-1 text-slate-100">{conn?.detail ?? 'Waiting for backend'}</div>
              {conn?.port_is_symlink && (
                <div className="mt-1 text-[11px] text-slate-400">
                  Symlink target: <code>{conn.port_target ?? 'broken'}</code>
                </div>
              )}
              <div className="mt-2 border-t border-slate-800/80 pt-2 text-[11px] text-slate-400">
                ESP32-C3 BLE (<code>C3-XZRR</code>) launcher command:
                <div className="mt-1 rounded bg-slate-950 px-2 py-1 text-cyan-300 select-all">
                  cd /Users/nikhilsharma/Desktop/c3-ble &amp;&amp; ./.venv/bin/python connect.py XZRR
                </div>
              </div>
            </div>
          </div>

          {/* Port Configuration & Detected Devices */}
          <div className="flex flex-col gap-3">
            <div className="rounded-md border border-slate-800/90 bg-[#0b111c] p-3">
              <div className="mb-2 text-xs font-semibold text-slate-200">Serial Port Target</div>
              <div className="flex flex-wrap gap-2">
                <input
                  type="text"
                  value={portInput}
                  onChange={(e) => setPortInput(e.target.value)}
                  className="min-w-[200px] flex-1 rounded border border-slate-700 bg-slate-900 px-2.5 py-1.5 font-mono text-xs text-slate-100 focus:border-cyan-400 focus:outline-none"
                  placeholder="/tmp/cu.c3-ble"
                />
                <input
                  type="number"
                  value={baudInput}
                  onChange={(e) => setBaudInput(Number(e.target.value) || 115200)}
                  className="w-24 rounded border border-slate-700 bg-slate-900 px-2.5 py-1.5 font-mono text-xs text-slate-100"
                />
                <button
                  type="button"
                  onClick={() => void robotStore.configureSerial(portInput, baudInput)}
                  className="rounded border border-cyan-500/40 bg-cyan-500/20 px-3 py-1.5 text-xs font-semibold text-cyan-200 hover:bg-cyan-500/30"
                >
                  Connect Port
                </button>
              </div>

              <div className="mt-2.5 space-y-1">
                <div className="text-[10px] font-semibold tracking-wider text-slate-400 uppercase">
                  Detected Ports
                </div>
                {ports.map((p) => (
                  <div
                    key={p.path}
                    className="flex items-center justify-between rounded border border-slate-800/80 bg-[#080d16] px-2.5 py-1 font-mono text-[11px]"
                  >
                    <div className="flex items-center gap-2">
                      <span
                        className={cn(
                          'h-2 w-2 rounded-full',
                          p.exists ? 'bg-emerald-400' : p.status === 'broken_symlink' ? 'bg-amber-400' : 'bg-slate-600',
                        )}
                      />
                      <span className="text-slate-200">{p.path}</span>
                      <span className="text-[10px] text-slate-500">({p.status})</span>
                    </div>
                    <button
                      type="button"
                      onClick={() => {
                        setPortInput(p.path);
                        void robotStore.configureSerial(p.path, baudInput);
                      }}
                      className="rounded border border-slate-700 px-2 py-0.5 text-[10px] text-cyan-300 hover:bg-slate-800"
                    >
                      Select
                    </button>
                  </div>
                ))}
              </div>
            </div>

            {hw && (
              <div className="rounded-md border border-slate-800/90 bg-[#0b111c] p-3 font-mono text-[11px] text-slate-300">
                <div className="mb-1 text-xs font-semibold text-slate-200">Verified Hardware Mapping</div>
                <div>MCU: {hw.mcu}</div>
                <div>IR (S1..S8): {hw.ir_pins.join(', ')}</div>
                <div>Left Motor: {hw.left_motor.in1}/{hw.left_motor.in2}, {hw.left_motor.pwm}</div>
                <div>Right Motor: {hw.right_motor.in3}/{hw.right_motor.in4}, {hw.right_motor.pwm}</div>
                <div>Encoders: L={hw.encoders.left}, R={hw.encoders.right} ({hw.encoders.ppr} PPR, Ø{hw.encoders.wheel_mm}mm)</div>
                {hw.ultrasonic && (
                  <div>Ultrasonic: TRIG={hw.ultrasonic.trig}, ECHO={hw.ultrasonic.echo}</div>
                )}
                {hw.buzzer && (
                  <div>Buzzer: S={hw.buzzer.signal}, -={hw.buzzer.gnd}, mid={hw.buzzer.power}</div>
                )}
              </div>
            )}
          </div>
        </div>
      </Panel>

      {/* Event Logs & Telemetry Recording */}
      <Panel
        title="System Event Log & Session Recording"
        subtitle={`${filteredEvents.length} shown • ${events.length} total buffered`}
        badge={
          rec?.active ? (
            <StatusPill tone="red" pulse>
              RECORDING ({rec.recorded_count} samples)
            </StatusPill>
          ) : (
            <StatusPill tone="slate">IDLE</StatusPill>
          )
        }
        actions={
          <div className="flex flex-wrap items-center gap-2">
            <button
              type="button"
              onClick={() => void robotStore.setRecording(!(rec?.active ?? false))}
              className={cn(
                'inline-flex items-center gap-1.5 rounded border px-2.5 py-1 text-xs font-semibold',
                rec?.active
                  ? 'border-red-500/50 bg-red-500/20 text-red-200 hover:bg-red-500/30'
                  : 'border-emerald-500/40 bg-emerald-500/15 text-emerald-200 hover:bg-emerald-500/25',
              )}
            >
              <CircleDot className="h-3.5 w-3.5" />
              {rec?.active ? 'Stop Recording' : 'Start Recording'}
            </button>

            <a
              href={apiUrl('/api/export/telemetry.csv?recorded=true')}
              className="inline-flex items-center gap-1 rounded border border-cyan-500/40 bg-cyan-500/15 px-2.5 py-1 text-xs text-cyan-200 hover:bg-cyan-500/25"
            >
              <Download className="h-3.5 w-3.5" />
              Recorded Telemetry CSV
            </a>

            <button
              type="button"
              onClick={() => void robotStore.downloadPathCsv()}
              className="inline-flex items-center gap-1 rounded border border-emerald-500/40 bg-emerald-500/15 px-2.5 py-1 text-xs text-emerald-200 hover:bg-emerald-500/25"
              title="Download robot trajectory + obstacle coordinates CSV (robot_path.csv)"
            >
              <Download className="h-3.5 w-3.5" />
              Path CSV
            </button>

            <a
              href={apiUrl('/api/export/events.csv')}
              className="inline-flex items-center gap-1 rounded border border-slate-700 bg-slate-900 px-2.5 py-1 text-xs text-slate-200 hover:bg-slate-800"
            >
              <Download className="h-3.5 w-3.5" />
              Events CSV
            </a>

            <button
              type="button"
              onClick={() => void robotStore.clearBackendEvents()}
              className="inline-flex items-center gap-1 rounded border border-slate-700 bg-slate-900 px-2 py-1 text-xs text-slate-300 hover:bg-slate-800"
            >
              <Trash2 className="h-3.5 w-3.5" />
              Clear Logs
            </button>
          </div>
        }
      >
        {/* Filter bar */}
        <div className="mb-3 flex flex-wrap items-center gap-2">
          <div className="relative min-w-[200px] flex-1">
            <Search className="absolute top-1/2 left-2.5 h-3.5 w-3.5 -translate-y-1/2 text-slate-500" />
            <input
              type="text"
              value={searchText}
              onChange={(e) => setSearchText(e.target.value)}
              placeholder="Search event log..."
              className="w-full rounded border border-slate-700 bg-[#0b111c] py-1.5 pr-3 pl-8 text-xs text-slate-100 focus:border-cyan-400 focus:outline-none"
            />
          </div>

          <select
            value={categoryFilter}
            onChange={(e) => setCategoryFilter(e.target.value)}
            className="rounded border border-slate-700 bg-[#0b111c] px-2.5 py-1.5 font-mono text-xs text-slate-200"
          >
            <option value="ALL">Category: ALL</option>
            <option value="CONNECTION">CONNECTION</option>
            <option value="CONTROL">CONTROL</option>
            <option value="PARAM">PARAM</option>
            <option value="MOTOR">MOTOR</option>
            <option value="LINE">LINE</option>
            <option value="SYSTEM">SYSTEM</option>
          </select>

          <select
            value={severityFilter}
            onChange={(e) => setSeverityFilter(e.target.value)}
            className="rounded border border-slate-700 bg-[#0b111c] px-2.5 py-1.5 font-mono text-xs text-slate-200"
          >
            <option value="ALL">Severity: ALL</option>
            <option value="INFO">INFO</option>
            <option value="WARN">WARN</option>
            <option value="ERROR">ERROR</option>
          </select>
        </div>

        {/* Log Table */}
        <div className="max-h-96 overflow-auto rounded-md border border-slate-800/80 bg-[#080d16]">
          <table className="w-full border-collapse text-left font-mono text-xs">
            <thead className="sticky top-0 bg-[#0d1420] text-[10px] tracking-wider text-slate-400 uppercase">
              <tr className="border-b border-slate-800">
                <th className="px-3 py-2">Timestamp</th>
                <th className="px-3 py-2">Severity</th>
                <th className="px-3 py-2">Category</th>
                <th className="px-3 py-2">Source</th>
                <th className="px-3 py-2">Message</th>
              </tr>
            </thead>
            <tbody className="divide-y divide-slate-800/50">
              {filteredEvents.length === 0 ? (
                <tr>
                  <td colSpan={5} className="px-3 py-6 text-center text-slate-500">
                    No matching events.
                  </td>
                </tr>
              ) : (
                filteredEvents.map((ev) => (
                  <tr key={ev.id} className="hover:bg-slate-900/50">
                    <td className="px-3 py-1.5 whitespace-nowrap text-slate-400 tabular-nums">
                      {fmtTime(ev.wall_ms)}
                    </td>
                    <td className="px-3 py-1.5 whitespace-nowrap">
                      <span
                        className={cn(
                          'rounded border px-1.5 py-0.5 text-[10px] font-semibold',
                          ev.severity === 'ERROR' || ev.severity === 'CRITICAL'
                            ? 'border-red-500/40 bg-red-500/15 text-red-300'
                            : ev.severity === 'WARN'
                              ? 'border-amber-500/40 bg-amber-500/15 text-amber-300'
                              : 'border-cyan-500/30 bg-cyan-500/10 text-cyan-300',
                        )}
                      >
                        {ev.severity}
                      </span>
                    </td>
                    <td className="px-3 py-1.5 whitespace-nowrap text-slate-300">{ev.category}</td>
                    <td className="px-3 py-1.5 whitespace-nowrap text-slate-400">{ev.source_mode}</td>
                    <td className="px-3 py-1.5 text-slate-200">{ev.message}</td>
                  </tr>
                ))
              )}
            </tbody>
          </table>
        </div>
      </Panel>
    </div>
  );
}

function DiagTile({
  label,
  value,
  tone,
}: {
  label: string;
  value: string;
  tone: 'emerald' | 'amber' | 'red' | 'cyan' | 'violet' | 'slate';
}) {
  const toneClass: Record<string, string> = {
    emerald: 'text-emerald-300',
    amber: 'text-amber-300',
    red: 'text-red-300',
    cyan: 'text-cyan-300',
    violet: 'text-violet-300',
    slate: 'text-slate-200',
  };
  return (
    <div className="rounded border border-slate-800/80 bg-[#0b111c] px-2.5 py-2">
      <div className="text-[10px] text-slate-400 uppercase">{label}</div>
      <div className={cn('mt-0.5 truncate font-mono text-xs font-semibold', toneClass[tone])}>
        {value}
      </div>
    </div>
  );
}
