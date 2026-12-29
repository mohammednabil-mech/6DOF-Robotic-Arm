import { ModeController } from '../core/Modes';
import { ExerciseDef, list } from '../learning/ExerciseRegistry';
import { h } from './dom';

const DH_EXERCISE_ID = 'dh-frame-assignment';

export class ExercisesPanel {
  readonly element: HTMLElement;
  private readonly listElement = h('div', { class: 'exercise-list' });

  constructor(private readonly modes: ModeController) {
    this.element = h('section', { class: 'card exercises-panel' },
      h('h3', {}, 'Exercises'),
      h('p', { class: 'muted small' }, 'Choose a guided exercise to begin.'),
      this.listElement);
    let activeExercise = modes.activeExercise;
    let revealed = modes.revealed;
    modes.on('change', (state) => {
      if (state.activeExercise !== activeExercise || state.revealed !== revealed) this.refresh();
      activeExercise = state.activeExercise;
      revealed = state.revealed;
    });
    this.refresh();
  }

  private refresh(): void {
    const exercises = list();
    const hasDhExercise = exercises.some((exercise) => exercise.id === DH_EXERCISE_ID);
    this.listElement.replaceChildren(
      ...exercises.map((exercise) => this.exerciseRow(exercise)),
      ...(hasDhExercise ? [] : [this.comingSoonRow()]),
    );
  }

  private exerciseRow(exercise: ExerciseDef): HTMLElement {
    const active = this.modes.activeExercise === exercise.id;
    const actions = active
      ? h('div', { class: 'exercise-actions' },
        h('button', {
          class: 'btn small',
          type: 'button',
          onclick: () => this.modes.reveal(),
          disabled: this.modes.revealed,
        }, this.modes.revealed ? 'Answer revealed' : 'Reveal answer'),
        h('button', {
          class: 'btn small',
          type: 'button',
          onclick: () => this.modes.finishExercise(),
        }, 'Finish'))
      : h('button', {
        class: 'btn small',
        type: 'button',
        onclick: () => this.modes.startExercise(exercise.id),
      }, 'Start');
    return h('div', { class: `exercise-row${active ? ' active' : ''}` },
      h('div', {},
        h('strong', {}, exercise.title),
        h('div', { class: 'muted small' }, exercise.summary),
        h('div', { class: 'exercise-level' }, exercise.level)),
      actions);
  }

  private comingSoonRow(): HTMLElement {
    return h('div', { class: 'exercise-row' },
      h('div', {},
        h('strong', {}, 'DH Frame Assignment'),
        h('div', { class: 'muted small' }, 'Coming soon')),
      h('button', { class: 'btn small', type: 'button', disabled: true }, 'Coming soon'));
  }
}
