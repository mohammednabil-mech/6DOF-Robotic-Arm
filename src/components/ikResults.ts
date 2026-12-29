import { IKResult, IKSolution } from '../kinematics/InverseKinematics';
import { SingularityLevel } from '../kinematics/Singularity';
import { toDeg } from '../kinematics/Transformation';
import { fmt, h } from './dom';

type IKDisplaySolution = IKSolution & { singularityLevel?: SingularityLevel };
type IKDisplayResult = Omit<IKResult, 'solutions' | 'best'> & {
  solutions: IKDisplaySolution[];
  best: IKDisplaySolution | null;
};

export function renderIKResults(r: IKDisplayResult | null, applySolution: (solution: IKSolution) => void): HTMLElement[] {
  if (!r) return [h('div', { class: 'muted small' }, 'No IK result yet.')];
  const cls = r.status === 'converged' ? 'ok' : r.status === 'failed' ? 'warn' : 'error';
  const out: HTMLElement[] = [h('div', { class: `msg ${cls}` }, r.message)];
  const mkRow = (solution: IKDisplaySolution, label: string, best: boolean) =>
    h('div', { class: `sol ${best ? 'best' : ''}` },
      h('div', { class: 'sol-head' }, h('strong', {}, label), h('span', { class: 'muted small' },
        `Δpos ${fmt(solution.positionError * 1000, 4)} mm · Δori ${fmt(toDeg(solution.orientationError), 4)}° · ${solution.iterations} it`),
      solution.singularityLevel
        ? h('span', { class: `badge singularity-badge level-${solution.singularityLevel}` }, `Singularity: ${solution.singularityLevel}`)
        : null,
      h('button', { class: 'btn small', onclick: () => applySolution(solution) }, solution.converged ? 'Apply' : 'Apply anyway')),
      h('code', { class: 'angles' }, `[${solution.q.map((v) => fmt(toDeg(v), 1)).join(', ')}]°` +
        (solution.atLimits.length ? `  at limit: ${solution.atLimits.map((i) => `J${i + 1}`).join(',')}` : '')));
  if (r.solutions.length) r.solutions.forEach((solution, i) => out.push(mkRow(solution, `Solution ${i + 1}${i === 0 ? ' (closest)' : ''}`, i === 0)));
  else if (r.best) out.push(mkRow(r.best, 'Best attempt (NOT converged)', false));
  return out;
}
