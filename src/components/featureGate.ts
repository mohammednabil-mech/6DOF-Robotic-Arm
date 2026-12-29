import { FEATURES, ModeController } from '../core/Modes';

export function gate(element: HTMLElement, featureId: string, modes: ModeController): () => void {
  const rule = FEATURES.find((feature) => feature.id === featureId);
  if (!rule) throw new Error(`Unknown feature id: ${featureId}`);
  const update = () => { element.hidden = !modes.isVisible(rule); };
  update();
  return modes.on('change', update);
}
