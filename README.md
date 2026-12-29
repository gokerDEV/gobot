<a href="https://goker.dev">
  <img align="right" src="https://raw.githubusercontent.com/gokerDEV/gobot/master/assets/logo-animation.svg" width="44" alt="goker" />
</a>

[![License: MIT](https://img.shields.io/badge/license-MIT-111113.svg)](./LICENSE)
[![Zero Dependencies](https://img.shields.io/badge/dependencies-0-111113.svg)](#)
[![Series: The Return of the Living Dead](https://img.shields.io/badge/series-living%20dead-111113.svg)](https://goker.me/the-return-of-the-living-dead)

# gobot

Interactive **Monte Carlo Localization (Particle Filter)** simulator for Probabilistic Robotics education — resurrected from a 2014 M.Sc. Computer Engineering homework at Yıldız Technical University into a zero-dependency TypeScript + HTML5 Canvas lab.

**[Open Interactive MCL Simulator & Methodology Guide →](https://gokerdev.github.io/gobot/)**

Companion discrete grid filter: **[js-mcl](https://gokerdev.github.io/js-mcl/)** (Markov / Histogram Localization).

---

## What You Can Explore

- **Step-by-Step Bayes Filter:** Run **Predict (Motion Model)**, **Sense (Gaussian Likelihood)**, and **Resample (Low-Variance Systematic Resampling)** individually or continuously.
- **Kidnapped Robot Problem:** Teleport the true robot silently and watch **Augmented MCL** random particle injection recover localization.
- **Live Convergence Telemetry:** Real-time SVG charts for Euclidean position error (px), cloud spread, and Effective Sample Size (`N_eff`).
- **Interactive Landmarks & Noise Controls:** Click on the map to add/move landmarks and adjust particle count (`N`), motion noise (`σ_m`), sensor noise (`σ_s`), and random recovery rate.

---

## Local Development

```bash
bun install
bun run dev      # Hot-reloading simulator
bun run verify   # Typecheck + unit tests + production build
```

## Legacy 2014 Archive

The original 2014 jQuery + Google Charts implementation is preserved intact in the [`legacy-2014`](https://github.com/gokerDEV/gobot/tree/legacy-2014) branch and [`v1.0.0-legacy`](https://github.com/gokerDEV/gobot/releases/tag/v1.0.0-legacy) git tag.

---

This is part of my ["The Return of the Living Dead"](https://goker.me/the-return-of-the-living-dead) project — returning 10+ year-old projects back to life with vibecoding (Gemini).

If you love free and open source software, [support me on GitHub](https://github.com/sponsors/gokerDEV).

---
<p>
  <a href="https://goker.dev">
    <img src="https://raw.githubusercontent.com/gokerDEV/gobot/master/assets/logo.svg" height="28" alt="goker" align="right" />
  </a>
</p>
