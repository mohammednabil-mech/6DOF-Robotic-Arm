import { Simulation } from '../core/Simulation';
import { Easing } from '../trajectory/TrajectoryPlanner';
import { toDeg } from '../kinematics/Transformation';
import { fmt, h, numberField, tip } from './dom';

/** Waypoints + joint-space playback controls. */
export class TrajectoryPanel {
  readonly element: HTMLElement;
  private list = h('div', { class: 'wp-list' });
  private bar = h('div', { class: 'bar-fill' });
  private info = h('div', { class: 'muted small' });
  private warn = h('div', { class: 'field-error' });
  private lastKey = '';

  constructor(private sim: Simulation, private getTarget: () => ReturnType<Simulation['currentPoseAsTarget']>) {
    const p = sim.planner;
    const dur = numberField({ value: p.segmentDuration, min: 0.1, step: 0.1 });
    dur.addEventListener('change', () => { const v = parseFloat(dur.value); if (v > 0.05) p.setSegmentDuration(v); else dur.value = String(p.segmentDuration); });
    const easing = h('select', { class: 'sel', value: p.easing },
      h('option', { value: 'smooth' }, 'Smooth (quintic)'),
      h('option', { value: 'linear' }, 'Linear'),
      h('option', { value: 'profiled' }, 'Profiled (velocity/acceleration limits)'));
    easing.addEventListener('change', () => { p.easing = easing.value as Easing; sim.emit('trajectory', null); });
    const loop = h('input', { type: 'checkbox' });
    loop.addEventListener('change', () => (p.loop = loop.checked));

    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Trajectory (joint space)', tip('Linear joint-space interpolation between waypoints, with optional smooth timing. Joint limits are respected.')),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn', onclick: () => sim.addWaypointFromCurrent() }, '+ Current pose'),
        h('button', { class: 'btn', onclick: () => sim.addWaypointFromIK(this.getTarget()) , title: 'Solve IK for the target in the IK panel and add the result' }, '+ IK target'),
        h('button', { class: 'btn', onclick: () => p.clear() }, 'Clear')),
      this.list, this.warn,
      h('div', { class: 'field' }, h('label', {}, 'Time / segment'), dur, h('span', { class: 'unit' }, 's')),
      h('div', { class: 'field' }, h('label', {}, 'Timing'), easing),
      h('label', { class: 'check' }, loop, ' Loop'),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn primary', onclick: () => sim.playTrajectory() }, '▶ Play'),
        h('button', { class: 'btn', onclick: () => sim.pauseTrajectory() }, '❚❚ Pause'),
        h('button', { class: 'btn', onclick: () => sim.resumeTrajectory() }, 'Resume'),
        h('button', { class: 'btn', onclick: () => sim.resetTrajectory() }, '⟲ Reset')),
      h('div', { class: 'bar' }, this.bar), this.info);

    sim.on('trajectory', () => this.refresh());
    this.refresh();
  }

  private refresh(): void {
    const p = this.sim.planner;
    const key = p.waypoints.map((w) => `${w.id}:${w.q.join(',')}`).join('|');
    if (key !== this.lastKey) {
      this.lastKey = key;
      this.list.replaceChildren(...(p.waypoints.length ? p.waypoints.map((w, i) =>
        h('div', { class: 'wp' },
          h('span', { class: 'wp-name' }, `${i + 1}. ${w.name}`),
          h('code', { class: 'angles' }, `[${w.q.map((v) => fmt(toDeg(v), 0)).join(', ')}]°`),
          h('button', { class: 'icon', title: 'Go to this waypoint', onclick: () => this.sim.glideTo(w.q) }, '⤓'),
          h('button', { class: 'icon', title: 'Overwrite with the current pose', onclick: () => p.updateWaypoint(w.id, this.sim.q) }, '⟳'),
          h('button', { class: 'icon', title: 'Move up', onclick: () => p.moveWaypoint(w.id, -1) }, '↑'),
          h('button', { class: 'icon', title: 'Move down', onclick: () => p.moveWaypoint(w.id, 1) }, '↓'),
          h('button', { class: 'icon', title: 'Delete', onclick: () => p.removeWaypoint(w.id) }, '✕')))
        : [h('div', { class: 'muted small' }, 'No waypoints yet. Pose the robot (or set an IK target) and add at least two.')]));
    }
    this.warn.textContent = p.limitProblems().join(' · ');
    this.bar.style.width = `${(p.progress * 100).toFixed(1)}%`;
    this.info.textContent = `${p.state} · ${fmt(p.time, 2)} / ${fmt(p.totalDuration, 2)} s · ${p.waypoints.length} waypoint${p.waypoints.length === 1 ? '' : 's'}`;
  }
}
