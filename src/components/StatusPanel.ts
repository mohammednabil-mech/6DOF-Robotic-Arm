import { Simulation } from '../core/Simulation';
import { Units } from '../core/Units';
import { toDeg } from '../kinematics/Transformation';
import { fmt, h, rafThrottle } from './dom';

/** Status pill (top bar) + "Calculations" tab: live FK pose, IK diagnostics and event log. */
export class StatusPanel {
  readonly element: HTMLElement;
  private pose = h('div', { class: 'kv' });
  private ik = h('div', { class: 'kv' });
  private log = h('div', { class: 'log' });

  constructor(private sim: Simulation, private pill: HTMLElement, private units: Units = new Units()) {
    this.element = h('div', { class: 'calc' },
      h('div', { class: 'calc-col' }, h('h4', {}, 'End-effector pose (forward kinematics)'), this.pose),
      h('div', { class: 'calc-col' }, h('h4', {}, 'Last IK run'), this.ik),
      h('div', { class: 'calc-col grow' }, h('h4', {}, 'Event log'), this.log));
    const t = rafThrottle(() => this.refresh());
    sim.on('joints', t);
    units.on('change', t);
    sim.on('ik', () => this.refreshIK());
    sim.on('status', () => this.refreshPill());
    sim.on('log', () => this.refreshLog());
    this.refresh(); this.refreshIK(); this.refreshPill(); this.refreshLog();
  }

  private kv(rows: Array<[string, string]>): HTMLElement[] {
    return rows.flatMap(([k, v]) => [h('span', { class: 'k' }, k), h('span', { class: 'v mono' }, v)]);
  }

  private refresh(): void {
    const fk = this.sim.fk, q = this.sim.q;
    const length = (metres: number) => `${fmt(this.units.toDisplay(metres), this.units.decimals)} ${this.units.label}`;
    this.pose.replaceChildren(...this.kv([
      ['X', length(fk.position[0])], ['Y', length(fk.position[1])], ['Z', length(fk.position[2])],
      ['Roll', `${fmt(toDeg(fk.rpy.roll), 3)}°`], ['Pitch', `${fmt(toDeg(fk.rpy.pitch), 3)}°`], ['Yaw', `${fmt(toDeg(fk.rpy.yaw), 3)}°`],
      ['q (deg)', q.map((v) => fmt(toDeg(v), 1)).join(', ')],
    ]));
  }

  private refreshIK(): void {
    const r = this.sim.ikResult;
    if (!r) { this.ik.replaceChildren(h('span', { class: 'muted' }, 'No IK run yet.')); return; }
    const b = r.best;
    this.ik.replaceChildren(...this.kv([
      ['Status', r.status], ['Seeds tried', String(r.seedsTried)], ['Distinct solutions', String(r.solutions.length)],
      ['Iterations (best)', b ? String(b.iterations) : '—'],
      ['Position error', b ? `${fmt(b.positionError * 1000, 5)} mm` : '—'],
      ['Orientation error', b ? `${fmt(toDeg(b.orientationError), 5)}°` : '—'],
      ['Target distance', `${fmt(r.targetDistance, 3)} m`], ['Max reach bound', `${fmt(r.maxReach, 3)} m`],
      ['Solve time', `${fmt(r.elapsedMs, 1)} ms`],
    ]));
  }

  private refreshPill(): void {
    const s = this.sim.status;
    this.pill.className = `pill ${s.level}`;
    this.pill.textContent = s.label;
  }

  private refreshLog(): void {
    this.log.replaceChildren(...this.sim.logs.slice(-40).reverse().map((e) =>
      h('div', { class: `log-line ${e.level}` }, h('span', { class: 'muted mono' }, new Date(e.time).toLocaleTimeString()), ' ', e.message)));
  }
}
