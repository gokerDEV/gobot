/**
 * Pure TypeScript Continuous 2D Monte Carlo Localization (Particle Filter) Engine.
 * Resurrected from goker's 2014 Probabilistic Robotics M.Sc. simulator (YTÜ).
 */

export interface Landmark {
  id: string;
  label: string;
  x: number;
  y: number;
  color: string;
}

export interface Pose {
  x: number;
  y: number;
  heading: number; // radians
}

export interface Particle extends Pose {
  weight: number;
}

export interface MCLConfig {
  worldWidth: number;
  worldHeight: number;
  particleCount: number;
  forwardNoise: number; // px std dev
  turnNoise: number; // rad std dev
  senseNoise: number; // px std dev
  randomRecoveryRate: number; // 0..0.25 fraction of particles injected uniformly (Augmented MCL)
  landmarks?: Landmark[];
  seed?: number;
}

export interface MCLMetrics {
  step: number;
  errorPx: number;
  headingErrorDeg: number;
  nEff: number;
  maxWeight: number;
  estimate: Pose;
  spreadPx: number;
}

export const DEFAULT_LANDMARKS: Landmark[] = [
  { id: 'L1', label: 'L1', x: 110, y: 85, color: '#ef4444' },
  { id: 'L2', label: 'L2', x: 570, y: 85, color: '#22c55e' },
  { id: 'L3', label: 'L3', x: 570, y: 315, color: '#3b82f6' },
  { id: 'L4', label: 'L4', x: 110, y: 315, color: '#f59e0b' },
  { id: 'L5', label: 'L5', x: 340, y: 65, color: '#a855f7' },
  { id: 'L6', label: 'L6', x: 340, y: 335, color: '#06b6d4' },
];

/** Fast deterministic PRNG (Mulberry32) when seed is provided, else Math.random. */
function makeRng(seed?: number): () => number {
  if (seed === undefined) return Math.random;
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) | 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Box-Muller transform for Gaussian random sampling N(mean, std^2). */
export function gaussianRandom(mean: number, std: number, rng: () => number = Math.random): number {
  if (std <= 0) return mean;
  let u1 = 0;
  let u2 = 0;
  while (u1 <= 1e-12) u1 = rng();
  u2 = rng();
  const z0 = Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  return mean + z0 * std;
}

/** Log-safe Gaussian probability density N(x | mu, sigma^2). */
export function gaussianPdf(x: number, mu: number, sigma: number): number {
  const s = Math.max(sigma, 1e-3);
  const diff = x - mu;
  return Math.exp(-0.5 * (diff * diff) / (s * s)) / (s * Math.sqrt(2 * Math.PI));
}

export function wrapAngle(rad: number): number {
  const twoPi = Math.PI * 2;
  let a = rad % twoPi;
  if (a < 0) a += twoPi;
  return a;
}

export function angleDiff(a: number, b: number): number {
  let d = ((a - b + Math.PI) % (Math.PI * 2)) - Math.PI;
  if (d < -Math.PI) d += Math.PI * 2;
  return d;
}

export class MonteCarloLocalizer {
  config: MCLConfig;
  landmarks: Landmark[];
  robot: Pose;
  particles: Particle[] = [];
  lastMeasurements: number[] = [];
  history: MCLMetrics[] = [];
  stepCount = 0;
  private rng: () => number;

  constructor(config: Partial<MCLConfig> = {}) {
    this.config = {
      worldWidth: 680,
      worldHeight: 400,
      particleCount: 350,
      forwardNoise: 3.5,
      turnNoise: 0.08,
      senseNoise: 24,
      randomRecoveryRate: 0.03,
      ...config,
    };
    this.rng = makeRng(this.config.seed);
    this.landmarks = (this.config.landmarks ?? DEFAULT_LANDMARKS).map((l) => ({ ...l }));
    this.robot = {
      x: this.config.worldWidth * 0.5,
      y: this.config.worldHeight * 0.5,
      heading: 0,
    };
    this.resetParticles();
  }

  private clampX(x: number): number {
    const pad = 16;
    return Math.max(pad, Math.min(this.config.worldWidth - pad, x));
  }

  private clampY(y: number): number {
    const pad = 16;
    return Math.max(pad, Math.min(this.config.worldHeight - pad, y));
  }

  private spawnUniformParticle(weight: number): Particle {
    const pad = 18;
    return {
      x: pad + this.rng() * (this.config.worldWidth - pad * 2),
      y: pad + this.rng() * (this.config.worldHeight - pad * 2),
      heading: this.rng() * Math.PI * 2,
      weight,
    };
  }

  resetParticles(count = this.config.particleCount): void {
    this.config.particleCount = Math.max(20, Math.min(1500, Math.round(count)));
    const w = 1 / this.config.particleCount;
    this.particles = Array.from({ length: this.config.particleCount }, () => this.spawnUniformParticle(w));
    this.stepCount = 0;
    this.history = [];
    this.lastMeasurements = [];
    this.recordMetrics();
  }

  /** Step 1 — Motion Prediction: move robot and propagate particles with motion noise. */
  predict(turnRad: number, forwardPx: number): void {
    this.robot.heading = wrapAngle(this.robot.heading + turnRad);
    this.robot.x = this.clampX(this.robot.x + Math.cos(this.robot.heading) * forwardPx);
    this.robot.y = this.clampY(this.robot.y + Math.sin(this.robot.heading) * forwardPx);

    for (const p of this.particles) {
      const noisyTurn = turnRad + gaussianRandom(0, this.config.turnNoise, this.rng);
      const noisyDist = forwardPx + gaussianRandom(0, this.config.forwardNoise, this.rng);
      p.heading = wrapAngle(p.heading + noisyTurn);
      p.x = this.clampX(p.x + Math.cos(p.heading) * noisyDist);
      p.y = this.clampY(p.y + Math.sin(p.heading) * noisyDist);
    }
  }

  /** True robot takes noisy range measurements to every landmark. */
  measureRobotSensors(): number[] {
    this.lastMeasurements = this.landmarks.map((lm) => {
      const trueDist = Math.hypot(this.robot.x - lm.x, this.robot.y - lm.y);
      return Math.max(0, trueDist + gaussianRandom(0, this.config.senseNoise, this.rng));
    });
    return this.lastMeasurements;
  }

  /** Step 2 — Sensor Update: re-weight particles via Gaussian measurement likelihood. */
  sense(measurements?: number[]): number[] {
    const z = measurements ?? this.measureRobotSensors();
    const sigma = Math.max(this.config.senseNoise, 4);
    let maxLogW = -Infinity;
    const logWeights = new Float64Array(this.particles.length);

    for (let i = 0; i < this.particles.length; i++) {
      const p = this.particles[i];
      let logProb = 0;
      for (let k = 0; k < this.landmarks.length; k++) {
        const lm = this.landmarks[k];
        const expectedDist = Math.hypot(p.x - lm.x, p.y - lm.y);
        const diff = expectedDist - z[k];
        logProb += -0.5 * (diff * diff) / (sigma * sigma);
      }
      logWeights[i] = logProb;
      if (logProb > maxLogW) maxLogW = logProb;
    }

    // Log-sum-exp normalization prevents floating-point underflow
    let sumW = 0;
    for (let i = 0; i < this.particles.length; i++) {
      const w = Math.exp(logWeights[i] - maxLogW);
      this.particles[i].weight = w;
      sumW += w;
    }

    if (sumW <= 0 || !Number.isFinite(sumW)) {
      const uniform = 1 / this.particles.length;
      for (const p of this.particles) p.weight = uniform;
    } else {
      for (const p of this.particles) p.weight /= sumW;
    }

    return z;
  }

  /** Step 3 — Low-Variance Systematic Resampling (+ Augmented MCL random recovery). */
  resample(): void {
    const N = this.particles.length;
    if (N === 0) return;

    const randomCount = Math.floor(N * Math.max(0, Math.min(0.25, this.config.randomRecoveryRate)));
    const keepCount = N - randomCount;
    const next: Particle[] = [];
    const step = 1 / keepCount;
    let r = this.rng() * step;
    let c = this.particles[0].weight;
    let idx = 0;

    for (let m = 0; m < keepCount; m++) {
      const u = r + m * step;
      while (u > c && idx < N - 1) {
        idx++;
        c += this.particles[idx].weight;
      }
      const src = this.particles[idx];
      next.push({
        x: this.clampX(src.x + gaussianRandom(0, 1.2, this.rng)),
        y: this.clampY(src.y + gaussianRandom(0, 1.2, this.rng)),
        heading: wrapAngle(src.heading + gaussianRandom(0, 0.03, this.rng)),
        weight: 1 / N,
      });
    }

    for (let k = 0; k < randomCount; k++) {
      next.push(this.spawnUniformParticle(1 / N));
    }

    this.particles = next;
    this.stepCount++;
    this.recordMetrics();
  }

  /** Full Bayes filter cycle: Predict -> Sense -> Resample. */
  step(turnRad: number, forwardPx: number): MCLMetrics {
    this.predict(turnRad, forwardPx);
    this.sense();
    this.resample();
    return this.history[this.history.length - 1];
  }

  /** Kidnapped Robot Problem: silently teleport true robot without informing particles. */
  kidnap(): Pose {
    const pad = 48;
    this.robot = {
      x: pad + this.rng() * (this.config.worldWidth - pad * 2),
      y: pad + this.rng() * (this.config.worldHeight - pad * 2),
      heading: this.rng() * Math.PI * 2,
    };
    this.lastMeasurements = [];
    this.recordMetrics();
    return { ...this.robot };
  }

  /** Weighted posterior mean pose (using circular mean for heading) + cloud spread. */
  estimatePose(): { pose: Pose; spreadPx: number; nEff: number; maxWeight: number } {
    let meanX = 0;
    let meanY = 0;
    let sinSum = 0;
    let cosSum = 0;
    let sumSqW = 0;
    let maxWeight = 0;

    for (const p of this.particles) {
      meanX += p.x * p.weight;
      meanY += p.y * p.weight;
      sinSum += Math.sin(p.heading) * p.weight;
      cosSum += Math.cos(p.heading) * p.weight;
      sumSqW += p.weight * p.weight;
      if (p.weight > maxWeight) maxWeight = p.weight;
    }

    let varDist = 0;
    for (const p of this.particles) {
      const dx = p.x - meanX;
      const dy = p.y - meanY;
      varDist += p.weight * (dx * dx + dy * dy);
    }

    return {
      pose: { x: meanX, y: meanY, heading: wrapAngle(Math.atan2(sinSum, cosSum)) },
      spreadPx: Math.sqrt(varDist),
      nEff: sumSqW > 0 ? 1 / sumSqW : 0,
      maxWeight,
    };
  }

  recordMetrics(): MCLMetrics {
    const { pose, spreadPx, nEff, maxWeight } = this.estimatePose();
    const errorPx = Math.hypot(pose.x - this.robot.x, pose.y - this.robot.y);
    const headingErrorDeg = Math.abs(angleDiff(pose.heading, this.robot.heading)) * (180 / Math.PI);
    const m: MCLMetrics = {
      step: this.stepCount,
      errorPx,
      headingErrorDeg,
      nEff,
      maxWeight,
      estimate: pose,
      spreadPx,
    };
    this.history.push(m);
    if (this.history.length > 80) this.history.shift();
    return m;
  }
}
