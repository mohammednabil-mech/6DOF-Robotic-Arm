import { SceneView, ViewPreset } from '../visualization/Scene';
import { h } from './dom';
import { ViewFlag, ViewState } from './ViewState';

/** Floating toolbar on the 3D viewport: camera presets and display toggles. */
export class ViewControls {
  readonly element: HTMLElement;
  constructor(scene: SceneView, state: ViewState) {
    const view = (p: ViewPreset, label: string) => h('button', { class: 'chip', onclick: () => scene.setView(p) }, label);
    const chips: Record<string, HTMLElement> = {};
    const flag = (f: ViewFlag, label: string, title: string) => {
      const b = h('button', { class: 'chip toggle', title, onclick: () => state.toggle(f) }, label);
      b.classList.toggle('on', state.get(f));
      chips[f] = b;
      return b;
    };
    this.element = h('div', { class: 'view-controls' },
      h('div', { class: 'chip-group' }, view('iso', 'Iso'), view('front', 'Front'), view('side', 'Side'), view('top', 'Top')),
      h('div', { class: 'chip-group' },
        flag('frames', 'Frames', 'Show DH coordinate frames 0–6'), flag('path', 'Path', 'Show planned trajectory path'),
        flag('target', 'Target', 'Show IK target marker'), flag('workspace', 'Workspace', 'Show sampled workspace'),
        flag('table', 'Table', 'Show workbench'), flag('tableDims', 'Table dims', 'Show workbench dimensions'),
        flag('robotDims', 'Robot dims', 'Show robot dimensions'),
        flag('workspaceBox', 'Workspace box', 'Show sampled workspace bounds'),
        flag('workspaceDims', 'Workspace dims', 'Show sampled axis extents'),
        flag('workspaceSlice', 'Workspace slice', 'Show the selected sampled cross-section'),
        flag('reachMap', 'Reach map', 'Show solved and unsolved tabletop cells'),
        flag('jointLimits', 'Joint limits', "Show each joint's configured travel arc")));
    state.onChange((f, v) => chips[f].classList.toggle('on', v));
  }
}
