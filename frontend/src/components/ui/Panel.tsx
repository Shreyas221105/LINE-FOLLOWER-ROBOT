import type { ReactNode } from 'react';
import { cn } from '../../lib/utils';

interface PanelProps {
  title: string;
  subtitle?: string;
  badge?: ReactNode;
  actions?: ReactNode;
  className?: string;
  bodyClassName?: string;
  children: ReactNode;
}

export function Panel({
  title,
  subtitle,
  badge,
  actions,
  className,
  bodyClassName,
  children,
}: PanelProps) {
  return (
    <section
      className={cn(
        'flex flex-col rounded-lg border border-slate-800/90 bg-[#0d1420] shadow-sm',
        className,
      )}
    >
      <header className="flex flex-wrap items-center justify-between gap-2 border-b border-slate-800/80 px-3.5 py-2.5">
        <div className="flex min-w-0 items-center gap-2.5">
          <h2 className="truncate text-xs font-semibold tracking-wider text-slate-200 uppercase">
            {title}
          </h2>
          {badge}
          {subtitle && <span className="hidden truncate text-[11px] text-slate-400 sm:inline">{subtitle}</span>}
        </div>
        {actions && <div className="flex items-center gap-2">{actions}</div>}
      </header>
      <div className={cn('flex-1 p-3.5', bodyClassName)}>{children}</div>
    </section>
  );
}

export function StatusPill({
  tone,
  children,
  pulse = false,
}: {
  tone: 'emerald' | 'amber' | 'red' | 'cyan' | 'violet' | 'slate';
  children: ReactNode;
  pulse?: boolean;
}) {
  const styles: Record<string, string> = {
    emerald: 'border-emerald-500/40 bg-emerald-500/15 text-emerald-300',
    amber: 'border-amber-500/40 bg-amber-500/15 text-amber-300',
    red: 'border-red-500/45 bg-red-500/15 text-red-300',
    cyan: 'border-cyan-500/40 bg-cyan-500/15 text-cyan-300',
    violet: 'border-violet-500/40 bg-violet-500/15 text-violet-300',
    slate: 'border-slate-700 bg-slate-800/70 text-slate-300',
  };
  const dotStyles: Record<string, string> = {
    emerald: 'bg-emerald-400',
    amber: 'bg-amber-400',
    red: 'bg-red-400',
    cyan: 'bg-cyan-400',
    violet: 'bg-violet-400',
    slate: 'bg-slate-400',
  };

  return (
    <span
      className={cn(
        'inline-flex items-center gap-1.5 rounded border px-2 py-0.5 font-mono text-[11px] font-medium',
        styles[tone],
      )}
    >
      <span className={cn('h-1.5 w-1.5 rounded-full', dotStyles[tone], pulse && 'animate-pulse')} />
      {children}
    </span>
  );
}
