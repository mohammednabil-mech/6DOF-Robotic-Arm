/** Display toggles shared by the viewport toolbar and side panels. */
export type ViewFlag = 'frames' | 'path' | 'target' | 'workspace' | 'table' | 'tableDims' | 'robotDims' | 'workspaceBox' | 'workspaceDims' | 'workspaceSlice' | 'reachMap' | 'jointLimits' | 'ellipsoid' | 'ellipsoidAngular' | 'cartesianPath';

export class ViewState {
  private flags: Record<ViewFlag, boolean> = {
    frames: false, path: true, target: true, workspace: false, table: true, tableDims: false, robotDims: false,
    workspaceBox: false, workspaceDims: false, workspaceSlice: false, reachMap: false, jointLimits: false,
    ellipsoid: false, ellipsoidAngular: false, cartesianPath: false,
  };
  private listeners: Array<(flag: ViewFlag, value: boolean) => void> = [];
  get(f: ViewFlag): boolean { return this.flags[f]; }
  set(f: ViewFlag, v: boolean): void {
    if (this.flags[f] === v) return;
    this.flags[f] = v;
    this.listeners.forEach((l) => l(f, v));
  }
  toggle(f: ViewFlag): void { this.set(f, !this.flags[f]); }
  onChange(fn: (flag: ViewFlag, value: boolean) => void): void { this.listeners.push(fn); }
}
