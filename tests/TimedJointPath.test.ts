import { describe, expect, it } from 'vitest';
import { TimedJointPath } from '../src/trajectory/TimedJointPath';

describe('timed joint path', () => {
  it('linearly samples and supports playback state transitions', () => {
    const path = new TimedJointPath([0, 2, 5], [[0, 1], [2, 3], [5, 6]]);
    expect(path.sampleAt(-1)).toEqual([0, 1]);
    expect(path.sampleAt(3.5)).toEqual([3.5, 4.5]);
    expect(path.sampleAt(8)).toEqual([5, 6]);
    expect(path.play().ok).toBe(true);
    expect(path.advance(1)).toEqual([1, 2]);
    path.pause();
    expect(path.state).toBe('paused');
    expect(path.advance(1)).toBeNull();
    path.resume();
    expect(path.advance(4)).toEqual([5, 6]);
    expect(path.state).toBe('finished');
    expect(path.progress).toBe(1);
    expect(path.reset()).toEqual([0, 1]);
    expect(path.state).toBe('idle');
  });

  it('rejects malformed times and joint vectors', () => {
    expect(() => new TimedJointPath([0, 0], [[0], [1]])).toThrow(/increasing/);
    expect(() => new TimedJointPath([0, 1], [[], []])).toThrow(/nonempty/);
    expect(() => new TimedJointPath([0, 1], [[0], [Number.NaN]])).toThrow(/finite/);
  });
});
