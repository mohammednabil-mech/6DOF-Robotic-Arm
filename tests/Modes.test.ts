import { describe, expect, it } from 'vitest';
import { AppMode, FEATURES, ModeController } from '../src/core/Modes';

const expectedModes: Record<string, AppMode[]> = {
  robotPanel: ['basic', 'advanced', 'learning'],
  jointControls: ['basic', 'advanced', 'learning'],
  viewCameraPresets: ['basic', 'advanced', 'learning'],
  environmentCard: ['basic', 'advanced'],
  manipulationPanel: ['basic', 'advanced'],
  targetPanel: ['basic', 'advanced'],
  ikPanel: ['basic', 'advanced'],
  trajectoryPanel: ['basic', 'advanced'],
  workspacePanel: ['basic', 'advanced'],
  tableReachMapPanel: ['basic', 'advanced'],
  'tab:calculations': ['basic', 'advanced'],
  'tab:ikGuide': ['basic', 'advanced', 'learning'],
  'tab:motion': ['basic', 'advanced'],
  'tab:singularity': ['advanced'],
  'tab:dhParameters': ['basic', 'advanced'],
  'tab:matrices': ['basic', 'advanced'],
  'viewChip:frames': ['basic', 'advanced'],
  'viewChip:robotDims': ['basic', 'advanced'],
  'viewChip:path': ['basic', 'advanced'],
  'viewChip:target': ['basic', 'advanced'],
  'viewChip:workspace': ['basic', 'advanced'],
  'viewChip:table': ['basic', 'advanced'],
  'viewChip:tableDims': ['basic', 'advanced'],
  'viewChip:workspaceBox': ['basic', 'advanced'],
  'viewChip:workspaceDims': ['basic', 'advanced'],
  'viewChip:workspaceSlice': ['basic', 'advanced'],
  'viewChip:reachMap': ['basic', 'advanced'],
  'viewChip:jointLimits': ['basic', 'advanced'],
  'viewChip:ellipsoid': ['advanced'],
  'viewChip:ellipsoidAngular': ['advanced'],
  'viewChip:singularityStatus': ['advanced'],
  'viewChip:cartesianPath': ['advanced'],
  'panel:cartesian': ['advanced'],
  'panel:exercises': ['learning'],
  'panel:dhExercise': ['learning'],
};

describe('application modes', () => {
  it('matches the complete feature visibility matrix', () => {
    expect(FEATURES.map((rule) => rule.id).sort()).toEqual(Object.keys(expectedModes).sort());
    const modes: AppMode[] = ['basic', 'advanced', 'learning'];
    for (const mode of modes) {
      const controller = new ModeController(mode);
      for (const rule of FEATURES) {
        expect(controller.isVisible(rule), `${rule.id} in ${mode}`).toBe(expectedModes[rule.id].includes(mode));
      }
    }
  });

  it('hides spoilers only for the active unrevealed exercise', () => {
    const controller = new ModeController('basic');
    const dhTable = FEATURES.find((rule) => rule.id === 'tab:dhParameters');
    const robot = FEATURES.find((rule) => rule.id === 'robotPanel');
    if (!dhTable || !robot) throw new Error('Expected feature rules are missing.');

    expect(controller.isVisible(dhTable)).toBe(true);
    controller.startExercise('another-exercise');
    expect(controller.isVisible(dhTable)).toBe(true);
    controller.startExercise('dh-frame-assignment');
    expect(controller.isVisible(dhTable)).toBe(false);
    expect(controller.isVisible(robot)).toBe(true);
    controller.reveal();
    expect(controller.isVisible(dhTable)).toBe(true);
    controller.startExercise('dh-frame-assignment');
    expect(controller.isVisible(dhTable)).toBe(false);
    controller.finishExercise();
    expect(controller.isVisible(dhTable)).toBe(true);
  });

  it('emits state changes for mode and exercise lifecycle updates', () => {
    const controller = new ModeController();
    const changes: Array<{ mode: AppMode; activeExercise: string | null; revealed: boolean }> = [];
    controller.on('change', (state) => changes.push(state));

    controller.setMode('advanced');
    controller.startExercise('dh-frame-assignment');
    controller.reveal();
    controller.finishExercise();

    expect(changes).toEqual([
      { mode: 'advanced', activeExercise: null, revealed: false },
      { mode: 'advanced', activeExercise: 'dh-frame-assignment', revealed: false },
      { mode: 'advanced', activeExercise: 'dh-frame-assignment', revealed: true },
      { mode: 'advanced', activeExercise: null, revealed: false },
    ]);
  });

  it('keeps every feature that existed before modes visible in Basic', () => {
    const existingFeatureIds = [
      'robotPanel', 'jointControls', 'viewCameraPresets', 'environmentCard', 'targetPanel', 'ikPanel',
      'trajectoryPanel', 'workspacePanel', 'tableReachMapPanel', 'tab:calculations', 'tab:ikGuide',
      'tab:motion', 'tab:dhParameters', 'tab:matrices', 'viewChip:frames', 'viewChip:robotDims',
      'viewChip:path', 'viewChip:target', 'viewChip:workspace', 'viewChip:table', 'viewChip:tableDims',
      'viewChip:workspaceBox', 'viewChip:workspaceDims', 'viewChip:workspaceSlice', 'viewChip:reachMap',
      'viewChip:jointLimits',
    ];
    const controller = new ModeController('basic');
    for (const id of existingFeatureIds) {
      const rule = FEATURES.find((feature) => feature.id === id);
      expect(rule, `missing feature rule ${id}`).toBeDefined();
      expect(controller.isVisible(rule!), id).toBe(true);
    }
  });
});
