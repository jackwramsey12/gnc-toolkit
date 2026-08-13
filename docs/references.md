# Math References

Sources backing the math behind gnc-toolkit's algorithms, organized by subsystem. Add an entry whenever a spec or epic leans on a specific derivation, so the reasoning can be checked later without re-deriving it from scratch.

## gnc::navigation

- [Welch & Bishop, "An Introduction to the Kalman Filter," UNC Chapel Hill TR 95-041](https://www.fceia.unr.edu.ar/isis/kalman.pdf) — canonical derivation of the discrete linear Kalman filter predict/update cycle, extended to the EKF via Jacobian linearization. Primary reference for [epic-01-navigation-kalman-filter-core](epics/epic-01-navigation-kalman-filter-core.md).
- [Ribeiro, "Kalman and Extended Kalman Filters: Concept, Derivation and Properties" (Duke University)](https://people.duke.edu/~hpgavin/SystemID/References/Ribeiro-KalmanFilter-2004.pdf) — slower, more worked-out derivation of the EKF's first-order Taylor linearization step than Welch & Bishop.
- Thrun, Burgard, Fox, *Probabilistic Robotics* (MIT Press), Ch. 3 — textbook-depth treatment of both filters framed around robot state estimation.
