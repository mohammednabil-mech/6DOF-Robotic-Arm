import { RobotConfig, cloneConfig } from './RobotConfig';
import { FKResult, forwardKinematics } from '../kinematics/ForwardKinematics';
import { JointLimit, clampAngles } from '../kinematics/Limits';
import { DHRow } from '../kinematics/DHParameters';

/** Holds the robot description and its current joint vector (radians). */
export class Robot {
  config: RobotConfig;
  private _q: number[];
  private _fk: FKResult | null = null;

  constructor(config: RobotConfig) {
    this.config = cloneConfig(config);
    this._q = this.config.homeAngles.map((v) => v);
    this._q = clampAngles(this._q, this.limits);
  }

  get dh(): DHRow[] { return this.config.dh; }
  get limits(): JointLimit[] { return this.config.limits; }
  get q(): number[] { return this._q.slice(); }

  /** Sets joint angles (radians), clamped to limits. Returns indices that had to be clamped. */
  setAngles(q: readonly number[]): number[] {
    const clamped = clampAngles(q, this.limits);
    const hit = q.flatMap((v, i) => (Math.abs(v - clamped[i]) > 1e-12 ? [i] : []));
    this._q = clamped;
    this._fk = null;
    return hit;
  }

  setConfig(config: RobotConfig): void {
    this.config = cloneConfig(config);
    this._q = clampAngles(this._q, this.limits);
    this._fk = null;
  }

  invalidate(): void {
    this._q = clampAngles(this._q, this.limits);
    this._fk = null;
  }

  fk(): FKResult {
    if (!this._fk) this._fk = forwardKinematics(this.dh, this._q);
    return this._fk;
  }
}
