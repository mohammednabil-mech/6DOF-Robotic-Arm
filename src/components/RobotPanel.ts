import { Simulation } from '../core/Simulation';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { maxReach } from '../kinematics/InverseKinematics';
import { fmt, h, rafThrottle } from './dom';

/** Robot summary + documented assumptions. */
export class RobotPanel {
  readonly element: HTMLElement;
  private reach = h('span', { class: 'mono' });
  private zeroPose = h('span', { class: 'mono' });
  constructor(private sim: Simulation) {
    const assumptions = h('ul', { class: 'assumptions robot-assumptions' },
      h('li', {}, 'A generic 6-axis industrial arm with a spherical wrist; joints z₃, z₄, and z₅ intersect at the wrist centre.'),
      h('li', {}, 'All joints are revolute. Link lengths are in metres, and angles use radians internally and degrees in the interface.'),
      h('li', { class: 'robot-assumption-equation' },
        h('span', {}, 'Standard (distal) DH convention: '),
        h('sup', {}, 'i−1'), h('span', {}, 'T'), h('sub', {}, 'i'),
        h('span', {}, ' = '),
        h('i', {}, 'R'), h('sub', {}, 'z'), h('span', {}, '(θ'), h('sub', {}, 'i'), h('span', {}, ') '),
        h('i', {}, 'T'), h('sub', {}, 'z'), h('span', {}, '(d'), h('sub', {}, 'i'), h('span', {}, ') '),
        h('i', {}, 'T'), h('sub', {}, 'x'), h('span', {}, '(a'), h('sub', {}, 'i'), h('span', {}, ') '),
        h('i', {}, 'R'), h('sub', {}, 'x'), h('span', {}, '(α'), h('sub', {}, 'i'), h('span', {}, '); '),
        h('i', {}, 'θ'), h('sub', {}, 'i'), h('span', {}, ' = '),
        h('i', {}, 'q'), h('sub', {}, 'i'), h('span', {}, ' + offset'), h('sub', {}, 'i')),
      h('li', {}, 'The world frame is the base frame, with z up and x forward. The 3D model is rebuilt directly from the DH table.'),
      h('li', { class: 'robot-assumption-equation' },
        h('span', {}, 'Zero pose (q = 0), current configured TCP = '),
        h('i', {}, 'p'),
        h('sub', {}, 'TCP'),
        h('span', {}, ' = '), this.zeroPose),
      h('li', { class: 'robot-assumption-equation' },
        h('span', {}, 'Fixed-world-axis RPY orientation: '),
        h('i', {}, 'R'),
        h('span', {}, ' = '),
        h('i', {}, 'R'), h('sub', {}, 'z'), h('span', {}, '(ψ) '),
        h('i', {}, 'R'), h('sub', {}, 'y'), h('span', {}, '(θ) '),
        h('i', {}, 'R'), h('sub', {}, 'x'), h('span', {}, '(φ), '),
        h('span', {}, 'where φ = roll, θ = pitch, and ψ = yaw. Target pose: '),
        h('sup', {}, '0'), h('span', {}, 'T'), h('sub', {}, 'TCP'), h('span', {}, '.')),
      h('li', {}, 'Link masses, dynamics, and self-collision are not modelled; table collision checking uses an approximate capsule model.'));

    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Robot'),
      h('div', { class: 'kv small' },
        h('span', { class: 'k' }, 'Model'), h('span', { class: 'v' }, sim.config.name),
        h('span', { class: 'k' }, 'DOF'), h('span', { class: 'v' }, '6 revolute'),
        h('span', { class: 'k' }, 'Units'), h('span', { class: 'v' }, 'm · deg (UI) · rad (internal)'),
        h('span', { class: 'k' }, 'Reach bound'), this.reach),
      h('details', { class: 'details' }, h('summary', {}, 'Assumptions & dimensions'),
        assumptions));
    const t = rafThrottle(() => this.refresh());
    sim.on('config', t);
    this.refresh();
  }
  private refresh(): void {
    const dh = this.sim.config.dh;
    this.reach.textContent = `${fmt(maxReach(dh), 3)} m`;
    const p = forwardKinematics(dh, dh.map(() => 0)).position;
    this.zeroPose.textContent = `(${p.map((value) => fmt(value, 3)).join(', ')}) m`;
  }
}
