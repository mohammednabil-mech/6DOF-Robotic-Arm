import { AppMode, ModeController } from '../core/Modes';
import { h } from './dom';

const OPTIONS: Array<{ mode: AppMode; label: string; title: string }> = [
  { mode: 'basic', label: 'Basic', title: 'Core FK/IK/DH tools' },
  { mode: 'advanced', label: 'Advanced', title: 'Basic plus analysis and motion tools' },
  { mode: 'learning', label: 'Learning', title: 'Guided exercises' },
];

export class ModeSwitcher {
  readonly element: HTMLElement;
  private readonly buttons = new Map<AppMode, HTMLButtonElement>();

  constructor(private readonly modes: ModeController) {
    this.element = h('div', {
      class: 'mode-switcher',
      role: 'radiogroup',
      'aria-label': 'Application mode',
    });
    for (const option of OPTIONS) {
      const button = h('button', {
        type: 'button',
        class: 'mode-option',
        role: 'radio',
        title: option.title,
        'aria-label': `${option.label}: ${option.title}`,
        onclick: () => modes.setMode(option.mode),
        onkeydown: (event: KeyboardEvent) => this.onKeydown(event, option.mode),
      }, option.label);
      this.buttons.set(option.mode, button);
      this.element.append(button);
    }
    modes.on('change', () => this.update());
    this.update();
  }

  private onKeydown(event: KeyboardEvent, mode: AppMode): void {
    const current = OPTIONS.findIndex((option) => option.mode === mode);
    let next: number | null = null;
    if (event.key === 'ArrowRight' || event.key === 'ArrowDown') next = (current + 1) % OPTIONS.length;
    if (event.key === 'ArrowLeft' || event.key === 'ArrowUp') next = (current + OPTIONS.length - 1) % OPTIONS.length;
    if (event.key === 'Home') next = 0;
    if (event.key === 'End') next = OPTIONS.length - 1;
    if (next === null) return;
    event.preventDefault();
    const option = OPTIONS[next];
    this.modes.setMode(option.mode);
    this.buttons.get(option.mode)?.focus();
  }

  private update(): void {
    for (const option of OPTIONS) {
      const button = this.buttons.get(option.mode);
      if (!button) continue;
      const selected = this.modes.mode === option.mode;
      button.setAttribute('aria-checked', String(selected));
      button.tabIndex = selected ? 0 : -1;
      button.classList.toggle('selected', selected);
    }
  }
}
