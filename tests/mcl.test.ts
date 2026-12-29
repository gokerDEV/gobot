import { describe, expect, test } from 'bun:test';
import { MonteCarloLocalizer, gaussianPdf, gaussianRandom } from '../src/mcl';

describe('gobot Monte Carlo Localization', () => {
  test('Gaussian PDF peaks at mean', () => {
    expect(gaussianPdf(10, 10, 5)).toBeGreaterThan(gaussianPdf(15, 10, 5));
    expect(gaussianRandom(50, 0)).toBe(50);
  });

  test('converges accurately to true robot pose after sense + resample steps', () => {
    const mcl = new MonteCarloLocalizer({
      particleCount: 400,
      forwardNoise: 2,
      turnNoise: 0.04,
      senseNoise: 18,
      randomRecoveryRate: 0.02,
      seed: 42,
    });
    mcl.robot = { x: 240, y: 170, heading: 0.3 };

    for (let i = 0; i < 12; i++) {
      mcl.step(0.12, 14);
    }

    const latest = mcl.history[mcl.history.length - 1];
    expect(latest.errorPx).toBeLessThan(28);
    expect(latest.spreadPx).toBeLessThan(70);
  });

  test('recovers from Kidnapped Robot Problem with Augmented MCL random injection', () => {
    const mcl = new MonteCarloLocalizer({
      particleCount: 500,
      forwardNoise: 2.5,
      turnNoise: 0.05,
      senseNoise: 20,
      randomRecoveryRate: 0.06,
      seed: 1337,
    });

    // Converge first
    for (let i = 0; i < 10; i++) mcl.step(0.15, 12);
    expect(mcl.history[mcl.history.length - 1].errorPx).toBeLessThan(35);

    // Kidnap robot far away
    mcl.robot = { x: 520, y: 310, heading: 2.4 };
    mcl.recordMetrics();
    const afterKidnapError = mcl.history[mcl.history.length - 1].errorPx;
    expect(afterKidnapError).toBeGreaterThan(100);

    // Recover over subsequent filter steps
    for (let i = 0; i < 18; i++) mcl.step(0.1, 10);
    const recoveredError = mcl.history[mcl.history.length - 1].errorPx;
    expect(recoveredError).toBeLessThan(40);
  });

  test('weights always normalize cleanly to 1.0 even under extreme noise', () => {
    const mcl = new MonteCarloLocalizer({ particleCount: 150, senseNoise: 5, seed: 7 });
    mcl.sense();
    const sum = mcl.particles.reduce((acc, p) => acc + p.weight, 0);
    expect(Math.abs(sum - 1)).toBeLessThan(1e-9);
  });
});
