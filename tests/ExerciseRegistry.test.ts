import { describe, expect, it } from 'vitest';
import { list, register } from '../src/learning/ExerciseRegistry';

describe('exercise registry', () => {
  it('registers exercises and returns independent list data', () => {
    const exercise = {
      id: 'registry-test-exercise',
      title: 'Registry test',
      summary: 'A registry test exercise.',
      level: 'beginner',
    };
    register(exercise);
    const registered = list().find((item) => item.id === exercise.id);

    expect(registered).toEqual(exercise);
    if (!registered) throw new Error('Registered exercise was not returned.');
    registered.title = 'Changed outside registry';
    expect(list().find((item) => item.id === exercise.id)?.title).toBe(exercise.title);
  });
});
