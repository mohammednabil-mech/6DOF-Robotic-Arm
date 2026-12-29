import { Emitter } from './Emitter';

export type AppMode = 'basic' | 'advanced' | 'learning';

export interface FeatureRule {
  id: string;
  modes: AppMode[];
  spoilerFor?: string[];
}

export interface ModeState {
  mode: AppMode;
  activeExercise: string | null;
  revealed: boolean;
}

export const FEATURES: FeatureRule[] = [
  { id: 'robotPanel', modes: ['basic', 'advanced', 'learning'] },
  { id: 'jointControls', modes: ['basic', 'advanced', 'learning'] },
  { id: 'viewCameraPresets', modes: ['basic', 'advanced', 'learning'] },
  { id: 'environmentCard', modes: ['basic', 'advanced'] },
  { id: 'targetPanel', modes: ['basic', 'advanced'] },
  { id: 'manipulationPanel', modes: ['basic', 'advanced'] },
  { id: 'ikPanel', modes: ['basic', 'advanced'] },
  { id: 'trajectoryPanel', modes: ['basic', 'advanced'] },
  { id: 'workspacePanel', modes: ['basic', 'advanced'] },
  { id: 'tableReachMapPanel', modes: ['basic', 'advanced'] },
  { id: 'tab:calculations', modes: ['basic', 'advanced'] },
  { id: 'tab:ikGuide', modes: ['basic', 'advanced', 'learning'] },
  { id: 'tab:motion', modes: ['basic', 'advanced'] },
  { id: 'tab:singularity', modes: ['advanced'] },
  { id: 'tab:dhParameters', modes: ['basic', 'advanced'], spoilerFor: ['dh-frame-assignment'] },
  { id: 'tab:matrices', modes: ['basic', 'advanced'], spoilerFor: ['dh-frame-assignment'] },
  { id: 'viewChip:frames', modes: ['basic', 'advanced'], spoilerFor: ['dh-frame-assignment'] },
  { id: 'viewChip:robotDims', modes: ['basic', 'advanced'], spoilerFor: ['dh-frame-assignment'] },
  { id: 'viewChip:path', modes: ['basic', 'advanced'] },
  { id: 'viewChip:target', modes: ['basic', 'advanced'] },
  { id: 'viewChip:workspace', modes: ['basic', 'advanced'] },
  { id: 'viewChip:table', modes: ['basic', 'advanced'] },
  { id: 'viewChip:tableDims', modes: ['basic', 'advanced'] },
  { id: 'viewChip:workspaceBox', modes: ['basic', 'advanced'] },
  { id: 'viewChip:workspaceDims', modes: ['basic', 'advanced'] },
  { id: 'viewChip:workspaceSlice', modes: ['basic', 'advanced'] },
  { id: 'viewChip:reachMap', modes: ['basic', 'advanced'] },
  { id: 'viewChip:jointLimits', modes: ['basic', 'advanced'] },
  { id: 'viewChip:ellipsoid', modes: ['advanced'] },
  { id: 'viewChip:ellipsoidAngular', modes: ['advanced'] },
  { id: 'viewChip:singularityStatus', modes: ['advanced'] },
  { id: 'viewChip:cartesianPath', modes: ['advanced'] },
  { id: 'panel:cartesian', modes: ['advanced'] },
  { id: 'panel:exercises', modes: ['learning'] },
  { id: 'panel:dhExercise', modes: ['learning'] },
];

type ModeEvents = { change: ModeState };

export class ModeController {
  private readonly events = new Emitter<ModeEvents>();
  private currentMode: AppMode;
  private currentExercise: string | null = null;
  private hasRevealed = false;

  constructor(initialMode: AppMode = 'basic') {
    this.currentMode = initialMode;
  }

  get mode(): AppMode { return this.currentMode; }
  get activeExercise(): string | null { return this.currentExercise; }
  get revealed(): boolean { return this.hasRevealed; }

  setMode(mode: AppMode): void {
    if (this.currentMode === mode) return;
    this.currentMode = mode;
    this.emitChange();
  }

  startExercise(id: string): void {
    if (this.currentExercise === id && !this.hasRevealed) return;
    this.currentExercise = id;
    this.hasRevealed = false;
    this.emitChange();
  }

  finishExercise(): void {
    if (this.currentExercise === null && !this.hasRevealed) return;
    this.currentExercise = null;
    this.hasRevealed = false;
    this.emitChange();
  }

  reveal(): void {
    if (this.hasRevealed) return;
    this.hasRevealed = true;
    this.emitChange();
  }

  isVisible(rule: FeatureRule): boolean {
    if (!rule.modes.includes(this.currentMode)) return false;
    return !(
      !this.hasRevealed &&
      this.currentExercise !== null &&
      rule.spoilerFor?.includes(this.currentExercise)
    );
  }

  on(event: 'change', listener: (state: ModeState) => void): () => void {
    return this.events.on(event, listener);
  }

  private emitChange(): void {
    this.events.emit('change', {
      mode: this.currentMode,
      activeExercise: this.currentExercise,
      revealed: this.hasRevealed,
    });
  }
}
