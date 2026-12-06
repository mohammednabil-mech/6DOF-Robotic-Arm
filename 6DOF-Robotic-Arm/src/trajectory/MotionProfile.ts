export interface MotionDynamics {
  maxVelocity: readonly number[];
  maxAcceleration: readonly number[];
  maxJerk?: readonly number[];
}

export interface MotionSample {
  q: number[];
  qd: number[];
  qdd: number[];
}

export interface MotionPlan {
  duration: number;
  sample(t: number): MotionSample;
}

export function validateMotionDynamics(dynamics: MotionDynamics, jointCount: number): string | null {
  if (dynamics.maxVelocity.length !== jointCount || dynamics.maxAcceleration.length !== jointCount) {
    return `Motion dynamics must contain ${jointCount} velocity and acceleration limits.`;
  }
  if (dynamics.maxVelocity.some((value) => !Number.isFinite(value) || value <= 0) ||
      dynamics.maxAcceleration.some((value) => !Number.isFinite(value) || value <= 0)) {
    return 'Velocity and acceleration limits must be positive finite values.';
  }
  if (dynamics.maxJerk && (dynamics.maxJerk.length !== jointCount ||
      dynamics.maxJerk.some((value) => !Number.isFinite(value) || value <= 0))) {
    return `Jerk limits must be positive finite values for all ${jointCount} joints.`;
  }
  return null;
}

/** Synchronized joint-space motion; when jerk limits exist, uses a bounded quintic S-curve. */
export function planMove(
  qFrom: readonly number[],
  qTo: readonly number[],
  dynamics: MotionDynamics,
  speed = 1,
): MotionPlan {
  if (qFrom.length !== qTo.length || qFrom.length === 0 ||
      [...qFrom, ...qTo].some((value) => !Number.isFinite(value))) {
    throw new Error('Motion endpoints must be nonempty finite joint vectors of equal length.');
  }
  const invalidDynamics = validateMotionDynamics(dynamics, qFrom.length);
  if (invalidDynamics) throw new Error(invalidDynamics);
  if (!Number.isFinite(speed) || speed <= 0 || speed > 1) {
    throw new Error('Speed override must be in the interval (0, 1].');
  }

  const delta = qFrom.map((value, index) => qTo[index] - value);
  const moving = delta.map((value) => Math.abs(value)).filter((value) => value > 0);
  if (moving.length === 0) {
    return { duration: 0, sample: () => ({ q: [...qTo], qd: qTo.map(() => 0), qdd: qTo.map(() => 0) }) };
  }

  const durationForJerk = dynamics.maxJerk
    ? Math.max(...delta.map((distance, index) => distance === 0 ? 0 :
      Math.cbrt(60 * Math.abs(distance) / (dynamics.maxJerk![index] * speed ** 3))))
    : 0;

  if (dynamics.maxJerk) {
    const duration = Math.max(
      durationForJerk,
      ...delta.map((distance, index) => distance === 0 ? 0 :
        1.875 * Math.abs(distance) / (dynamics.maxVelocity[index] * speed)),
      ...delta.map((distance, index) => distance === 0 ? 0 :
        Math.sqrt(5.773502691896258 * Math.abs(distance) / (dynamics.maxAcceleration[index] * speed ** 2))),
    );
    return {
      duration,
      sample: (time) => {
        const u = duration === 0 ? 1 : Math.min(1, Math.max(0, time / duration));
        const u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
        const s = 10 * u3 - 15 * u4 + 6 * u5;
        const sd = (30 * u2 - 60 * u3 + 30 * u4) / duration;
        const sdd = (60 * u - 180 * u2 + 120 * u3) / (duration * duration);
        if (time <= 0 || time >= duration) {
          return { q: time <= 0 ? [...qFrom] : [...qTo], qd: delta.map(() => 0), qdd: delta.map(() => 0) };
        }
        return {
          q: qFrom.map((value, index) => value + delta[index] * s),
          qd: delta.map((value) => value * sd),
          qdd: delta.map((value) => value * sdd),
        };
      },
    };
  }

  const pathVelocity = Math.min(...delta.map((distance, index) =>
    distance === 0 ? Number.POSITIVE_INFINITY : dynamics.maxVelocity[index] / Math.abs(distance)));
  const pathAcceleration = Math.min(...delta.map((distance, index) =>
    distance === 0 ? Number.POSITIVE_INFINITY : dynamics.maxAcceleration[index] / Math.abs(distance)));
  const peakVelocity = pathVelocity * speed;
  const acceleration = pathAcceleration * speed * speed;
  let accelerationTime = peakVelocity / acceleration;
  let cruiseTime: number;
  let peak: number;
  if (acceleration * accelerationTime * accelerationTime >= 1) {
    accelerationTime = Math.sqrt(1 / acceleration);
    peak = acceleration * accelerationTime;
    cruiseTime = 0;
  } else {
    peak = peakVelocity;
    cruiseTime = (1 - acceleration * accelerationTime * accelerationTime) / peak;
  }
  const duration = 2 * accelerationTime + cruiseTime;
  const accelerationDistance = 0.5 * acceleration * accelerationTime * accelerationTime;

  return {
    duration,
    sample: (time) => {
      const t = Math.min(duration, Math.max(0, time));
      let s: number, sd: number, sdd: number;
      if (t <= accelerationTime) {
        s = 0.5 * acceleration * t * t;
        sd = acceleration * t;
        sdd = acceleration;
      } else if (t <= accelerationTime + cruiseTime) {
        const cruiseT = t - accelerationTime;
        s = accelerationDistance + peak * cruiseT;
        sd = peak;
        sdd = 0;
      } else {
        const remaining = duration - t;
        s = 1 - 0.5 * acceleration * remaining * remaining;
        sd = acceleration * remaining;
        sdd = -acceleration;
      }
      if (t <= 0 || t >= duration) {
        return { q: t <= 0 ? [...qFrom] : [...qTo], qd: delta.map(() => 0), qdd: delta.map(() => 0) };
      }
      return {
        q: qFrom.map((value, index) => value + delta[index] * s),
        qd: delta.map((value) => value * sd),
        qdd: delta.map((value) => value * sdd),
      };
    },
  };
}

/** One acceleration-limited servo step for a commanded joint vector. */
export function stepServo(
  q: readonly number[],
  qd: readonly number[],
  commanded: readonly number[],
  dynamics: MotionDynamics,
  dt: number,
): MotionSample {
  if (q.length !== qd.length || q.length !== commanded.length ||
      [...q, ...qd, ...commanded].some((value) => !Number.isFinite(value))) {
    throw new Error('Servo vectors must be finite and have equal lengths.');
  }
  const invalidDynamics = validateMotionDynamics(dynamics, q.length);
  if (invalidDynamics) throw new Error(invalidDynamics);
  if (!Number.isFinite(dt) || dt <= 0) throw new Error('Servo step must be a positive finite duration.');

  const nextQ = [...q], nextQd = [...qd], qdd = new Array<number>(q.length).fill(0);
  for (let i = 0; i < q.length; i++) {
    const error = commanded[i] - q[i];
    const direction = Math.sign(error);
    const stoppingSpeed = Math.sqrt(2 * dynamics.maxAcceleration[i] * Math.abs(error));
    const desiredVelocity = direction * Math.min(dynamics.maxVelocity[i], stoppingSpeed);
    const maxDeltaV = dynamics.maxAcceleration[i] * dt;
    nextQd[i] = qd[i] + Math.max(-maxDeltaV, Math.min(maxDeltaV, desiredVelocity - qd[i]));
    nextQd[i] = Math.max(-dynamics.maxVelocity[i], Math.min(dynamics.maxVelocity[i], nextQd[i]));
    const candidate = q[i] + nextQd[i] * dt;
    if (Math.abs(error) <= maxDeltaV * dt && Math.abs(qd[i]) <= maxDeltaV) {
      nextQ[i] = commanded[i];
      nextQd[i] = 0;
    } else {
      nextQ[i] = candidate;
    }
    qdd[i] = (nextQd[i] - qd[i]) / dt;
  }
  return { q: nextQ, qd: nextQd, qdd };
}
