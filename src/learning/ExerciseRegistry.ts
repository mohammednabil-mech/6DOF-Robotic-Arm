export interface ExerciseDef {
  id: string;
  title: string;
  summary: string;
  level: string;
}

const exercises = new Map<string, ExerciseDef>();

export function register(exercise: ExerciseDef): void {
  exercises.set(exercise.id, { ...exercise });
}

export function list(): ExerciseDef[] {
  return Array.from(exercises.values(), (exercise) => ({ ...exercise }));
}
