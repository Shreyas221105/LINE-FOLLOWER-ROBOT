import { useEffect, useState } from 'react';
import { ControlPanel } from './components/ControlPanel';
import { DiagnosticsAndLogsPanel } from './components/DiagnosticsAndLogsPanel';
import { HeaderBar } from './components/HeaderBar';
import { IrArrayPanel } from './components/IrArrayPanel';
import { MotorMonitorPanel } from './components/MotorMonitorPanel';
import { ParameterControlPanel } from './components/ParameterControlPanel';
import { PidControllerPanel } from './components/PidControllerPanel';
import { RobotPathMapPanel } from './components/RobotPathMapPanel';
import { RobotSchematicCanvas } from './components/RobotSchematicCanvas';
import { StateAnalysisPanel } from './components/StateAnalysisPanel';
import { TelemetryChartsPanel } from './components/TelemetryChartsPanel';
import { robotStore, useRobotSnapshot } from './store/robotStore';

export function App() {
  const [activeTab, setActiveTab] = useState<string>('cockpit');
  const snap = useRobotSnapshot();

  useEffect(() => {
    robotStore.start();
  }, []);

  // Global keyboard E-STOP shortcut on Escape key
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        void robotStore.sendCommand('ESTOP').catch(() => {});
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, []);

  const conn = snap?.connection;

  return (
    <div className="flex min-h-screen flex-col bg-[#080c12] text-slate-100">
      <HeaderBar activeTab={activeTab} onTabChange={setActiveTab} />

      <main className="mx-auto w-full max-w-[1680px] flex-1 px-4 py-4">
        {activeTab === 'cockpit' && (
          <div className="flex flex-col gap-4">
            {/* Row 1: 2D Schematic + 8-Channel IR Array + State Analysis */}
            <div className="grid grid-cols-1 gap-4 xl:grid-cols-12">
              <div className="xl:col-span-5">
                <RobotSchematicCanvas />
              </div>
              <div className="flex flex-col gap-4 xl:col-span-7">
                <IrArrayPanel />
                <StateAnalysisPanel />
              </div>
            </div>

            {/* Row 2: 2D Odometry Path Trace + Obstacle Marks + Path CSV */}
            <RobotPathMapPanel />

            {/* Row 3: PD Controller Flow & Tuning */}
            <PidControllerPanel />

            {/* Row 3: Left/Right Motors + Coordination + Quick Commands */}
            <div className="grid grid-cols-1 gap-4 xl:grid-cols-12">
              <div className="xl:col-span-7">
                <MotorMonitorPanel />
              </div>
              <div className="flex flex-col gap-4 xl:col-span-5">
                <ControlPanel />
              </div>
            </div>

            {/* Row 4: Full 8-Channel Oscilloscope */}
            <TelemetryChartsPanel />

            {/* Row 5: Full Parameter Control Centre & BLE/Serial Diagnostics & Logs */}
            <ParameterControlPanel />
            <DiagnosticsAndLogsPanel />
          </div>
        )}

        {activeTab === 'path' && (
          <div className="flex flex-col gap-4">
            <RobotPathMapPanel tall />
          </div>
        )}

        {activeTab === 'charts' && (
          <div className="flex flex-col gap-4">
            <TelemetryChartsPanel />
          </div>
        )}

        {activeTab === 'tuning' && (
          <div className="flex flex-col gap-4">
            <ControlPanel />
            <ParameterControlPanel />
          </div>
        )}

        {activeTab === 'logs' && <DiagnosticsAndLogsPanel />}
      </main>

      {/* Persistent Diagnostics & Safety Footer */}
      <footer className="border-t border-slate-800/90 bg-[#0a0f18] px-4 py-2 font-mono text-[11px] text-slate-400">
        <div className="mx-auto flex max-w-[1680px] flex-wrap items-center justify-between gap-2">
          <div className="flex flex-wrap items-center gap-3">
            <span>
              PORT: <strong className="text-slate-200">{conn?.serial_port ?? '/tmp/cu.c3-ble'}</strong>{' '}
              ({conn?.port_exists ? 'present' : 'missing'})
            </span>
            <span>•</span>
            <span>
              PROTOCOL: <strong className="text-slate-200">{conn?.protocol ?? '—'}</strong>
            </span>
            <span>•</span>
            <span>
              ERRORS: <strong className="text-slate-200">{conn?.comm_errors ?? 0}</strong>
            </span>
            <span>•</span>
            <span>
              RECORDING:{' '}
              <strong className={snap?.recording.active ? 'text-red-400' : 'text-slate-300'}>
                {snap?.recording.active ? `ON (${snap.recording.recorded_count})` : 'OFF'}
              </strong>
            </span>
          </div>
          <div className="text-slate-500">
            Press <kbd className="rounded border border-slate-700 bg-slate-900 px-1 text-slate-300">ESC</kbd> for software E-STOP • Always keep physical motor power cutoff accessible
          </div>
        </div>
      </footer>
    </div>
  );
}

export default App;
