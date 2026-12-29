import { SceneView, ViewPreset } from '../visualization/Scene';
import { SingularityAnalysis } from '../kinematics/Singularity';
import { h } from './dom';
import { ViewFlag, ViewState } from './ViewState';

/** Floating toolbar on the 3D viewport: camera presets and display toggles. */
export class ViewControls {
  readonly element: HTMLElement;
  private readonly angularEllipsoidChip: HTMLElement;
  private readonly singularityStatus = h('span', {
    class: 'singularity-status',
    role: 'status',
    'aria-live': 'polite',
    hidden: true,
  });

  constructor(scene: SceneView, state: ViewState) {
    const view = (p: ViewPreset, label: string) => h('button', { class: 'chip', onclick: () => scene.setView(p) }, label);
    const chips: Record<string, HTMLElement> = {};
    const flag = (f: ViewFlag, label: string, title: string) => {
      const b = h('button', {
        class: 'chip toggle',
        title,
        'data-feature-id': `viewChip:${f}`,
        onclick: () => state.toggle(f),
      }, label);
      b.classList.toggle('on', state.get(f));
      chips[f] = b;
      return b;
    };
    this.angularEllipsoidChip = flag(
      'ellipsoidAngular',
      'Angular ellipsoid',
      'Show the angular manipulability ellipsoid',
    );
    this.element = h('div', { class: 'view-controls' },
      h('div', { class: 'chip-group', 'data-feature-id': 'viewCameraPresets' },
        view('iso', 'Iso'), view('front', 'Front'), view('side', 'Side'), view('top', 'Top')),
      h('div', { class: 'chip-group' },
        flag('frames', 'Frames', 'Show DH coordinate frames 0–6'), flag('path', 'Path', 'Show planned trajectory path'),
        flag('target', 'Target', 'Show IK target marker'), flag('workspace', 'Workspace', 'Show sampled workspace'),
        flag('table', 'Table', 'Show workbench'), flag('tableDims', 'Table dims', 'Show workbench dimensions'),
        flag('robotDims', 'Robot dims', 'Show robot dimensions'),
        flag('workspaceBox', 'Workspace box', 'Show sampled workspace bounds'),
        flag('workspaceDims', 'Workspace dims', 'Show sampled axis extents'),
        flag('workspaceSlice', 'Workspace slice', 'Show the selected sampled cross-section'),
        flag('reachMap', 'Reach map', 'Show solved and unsolved tabletop cells'),
        flag('jointLimits', 'Joint limits', "Show each joint's configured travel arc"),
        flag('ellipsoid', 'Linear ellipsoid', 'Show the scaled TCP linear manipulability ellipsoid'),
        flag('cartesianPath', 'Cartesian path', 'Show the ideal and planned Cartesian paths'),
        this.angularEllipsoidChip),
      h('div', { class: 'chip-group singularity-status-group', 'data-feature-id': 'viewChip:singularityStatus' },
        this.singularityStatus));
    state.onChange((f, v) => chips[f].classList.toggle('on', v));
  }

  setSingularityStatus(analysis: SingularityAnalysis): void {
    this.angularEllipsoidChip.textContent = analysis.isSphericalWrist ? 'Wrist angular ellipsoid' : 'Angular ellipsoid';
    this.angularEllipsoidChip.title = analysis.isSphericalWrist
      ? 'Show the TCP angular-velocity ellipsoid from wrist joints J4–J6'
      : 'Show the TCP angular-velocity ellipsoid from all joints';
    this.singularityStatus.hidden = analysis.level === 'ok';
    this.singularityStatus.className = `singularity-status level-${analysis.level}`;
    this.singularityStatus.textContent = analysis.level === 'ok'
      ? ''
      : `Singularity ${analysis.level}${analysis.types.length ? ` · ${analysis.types.join(', ')}` : ''}`;
  }
}
