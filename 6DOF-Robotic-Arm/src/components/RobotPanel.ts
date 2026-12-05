import { Simulation } from '../core/Simulation';
import { ROBOT_ASSUMPTIONS } from '../core/RobotConfig';
import { maxReach } from '../kinematics/InverseKinematics';
import { fmt, h, rafThrottle } from './dom';

/** Robot summary + documented assumptions. */
export class RobotPanel {
  readonly element: HTMLElement;
  private reach = h('span', { class: 'mono' });
  constructor(private sim: Simulation) {
    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Robot'),
      h('div', { class: 'kv small' },
        h('span', { class: 'k' }, 'Model'), h('span', { class: 'v' }, sim.config.name),
        h('span', { class: 'k' }, 'DOF'), h('span', { class: 'v' }, '6 revolute'),
        h('span', { class: 'k' }, 'Units'), h('span', { class: 'v' }, 'm · deg (UI) · rad (internal)'),
        h('span', { class: 'k' }, 'Reach bound'), this.reach),
      h('details', { class: 'details' }, h('summary', {}, 'Assumptions & dimensions'),
        h('ul', { class: 'assumptions' }, ...ROBOT_ASSUMPTIONS.map((a) => h('li', {}, a)))));
    const t = rafThrottle(() => this.refresh());
    sim.on('config', t);
    this.refresh();
  }
  private refresh(): void { this.reach.textContent = `${fmt(maxReach(this.sim.config.dh), 3)} m`; }
}
