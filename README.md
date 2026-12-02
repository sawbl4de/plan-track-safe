# plan-track-safe

**Plan, track, stay safe:** trajectory optimization, model predictive control and safety filters for underactuated robots, built from scratch in Python.

This repository is my self-study project for robotics research. It starts from basic simulation and linear control on the cart-pole and builds towards trajectory optimization (direct collocation), MPC tracking, safety filters and online model learning. Every result here can be rerun from the notebooks in this repo.

---

## Status

| Stage | What | Status |
|---|---|---|
| 1 | Pendulum: nonlinear vs. linearized simulation | ✅ Done |
| 2 | Cart-pole: dynamics, linearization, controllability, pole placement, LQR | ✅ Done |
| 3 | `CartPole` class, recoverable-angle study, animation | 🔄 In progress |
| 4 | LQR as a QP (CVXPY), MPC with input limits | ⏳ Next |
| 5 | **Module A:** cart-pole swing-up by direct collocation (CasADi + IPOPT) | ⏳ Planned |
| 6 | **Module C1:** MPC tracking of the swing-up trajectory | ⏳ Planned |
| 7 | **Module B:** ROAHM's MAGMA heat-flow optimizer on the AgileX PiPER arm | ⏳ Planned |
| 8 | **Stretch:** CBF safety filter (C2), online learning of model error (C3) | ⏳ Planned |

---

## Setup

```bash
git clone https://github.com/sawbl4de/plan-track-safe.git
cd plan-track-safe
python3 -m venv .venv
source .venv/bin/activate
pip install numpy scipy matplotlib jupyter ipykernel
```

Open the notebooks in VS Code or Jupyter and select the `.venv` kernel.

---

## Repository structure

```
plan-track-safe/
├── day03_pendulum.ipynb        # nonlinear vs. linearized pendulum
├── day04_cartpole_lqr.ipynb    # cart-pole: linearization, controllability, pole placement, LQR
├── results/                    # saved figures
└── README.md
```

---

## Result 1: When does linearization fail? (pendulum)

**Problem.** A frictionless pendulum of length L is released from rest at angle θ₀, measured from hanging straight down. I compare the true dynamics with the small-angle approximation sin θ ≈ θ:

- Nonlinear: θ̈ = −(g/L) sin θ
- Linearized: θ̈ = −(g/L) θ

Both are written as first-order systems with state x = [θ, θ̇] and integrated with `scipy.integrate.solve_ivp` for 10 s (g = 9.81, L = 1).

**Result.** Largest difference between the two predicted angles over 10 s:

| Starting angle | Largest gap |
|---|---|
| 10° | 0.6° |
| 90° | 178.8° |
| 170° | 339.3° |

**Interpretation.** Near the bottom, sin θ ≈ θ is accurate and the two models agree. Further away, the real pendulum swings more slowly than the linear model predicts (its period grows with amplitude), so the two drift out of phase. At 170° the gap reaches almost the largest physically possible value, 170° − (−170°) = 340°.

![Pendulum from 170 degrees](results/pendulum_170deg.png)

### Lesson: check simulations against physics you already know

My first run gave a gap of **633.5°** at 170°. That is impossible: a frictionless pendulum released from rest at 170° conserves energy and can never pass ±170°. The equations were correct, but `solve_ivp`'s default tolerance (`rtol=1e-3`) let integration error accumulate near the unstable upright position until the simulated pendulum tipped over the top. Tightening the tolerances to `rtol=1e-8, atol=1e-10` fixed it.

A simulation can run without errors and still be wrong. Energy conservation caught this one.

---

## Result 2: Balancing the cart-pole with pole placement and LQR

**System.** The inverted pendulum on a cart from Brunton & Kutz, *Data-Driven Science and Engineering* (1st ed.), Section 8.7. State x = [x, v, θ, ω] (cart position, cart velocity, pendulum angle, angular velocity); input u is the horizontal force on the cart; θ = π is upright. Parameters: m = 1, M = 5, L = 2, g = −10 (the book's sign convention), δ = 1.

**Steps.**

1. **Nonlinear dynamics**, a Python version of the book's Code 8.2.
2. **Linearization** about upright, x* = [0, 0, π, 0], giving ẋ = Ax + Bu. Open-loop eigenvalues: **0, −2.4674, −0.1665, 2.4339**. The positive eigenvalue is why the pendulum falls without control.
3. **Controllability:** rank[B, AB, A²B, A³B] = **4**, so the single cart force can steer all four states.
4. **Two controllers** of the form u = −K(x − w_r):
   - *Pole placement* (`scipy.signal.place_poles`): I choose the closed-loop eigenvalues.
   - *LQR* (`scipy.linalg.solve_continuous_are`, K = R⁻¹BᵀP): K minimizes J = ∫(xᵀQx + uᵀRu) dt.
5. **Simulation on the nonlinear model**, starting from x₀ = [−1, 0, π + 0.1, 0] and moving the cart to w_r = [1, 0, π, 0].

![Cart-pole: pole placement vs. LQR](results/cartpole_lqr.png)

The cart first moves the *wrong* way before heading to +1. This is non-minimum-phase behaviour: to move the cart right while keeping the pendulum up, the controller must first tip the pendulum right, which means pushing left.

**Comparison** (settling time = time after which the cart stays within 2% of the target):

| Controller | Settling time | Max force |
|---|---|---|
| Pole placement, poles −1.1 … −1.4 | 8.65 s | 20.6 N |
| Pole placement, poles −3 … −4.5 | 1.77 s | 505.6 N |
| LQR, Q = I, R = 0.0001 | 5.83 s | 349.1 N |
| LQR, Q = I, R = 1 | > 10 s | 17.4 N |

**What Q and R do.** Q penalizes state error and R penalizes control effort; LQR finds the K that minimizes their weighted sum. Their *ratio* sets the behaviour. With R = 0.0001, force is nearly free, so the gains are large (the cart-position gain is exactly √(Q/R) = 100) and the response is fast but needs about 350 N. With R = 1, the peak force falls to about 17 N but the cart takes over 10 s to settle. Pole placement shows the same trade-off: moving the eigenvalues from −1.1…−1.4 to −3…−4.5 cuts settling time from 8.65 s to 1.77 s but raises the peak force about 25-fold, from 21 N to 506 N. A real motor has a force limit, which is what MPC with input constraints (next stage) is for.

### Lesson: verify the model before using it

I checked my hand-derived A and B against a **numerical Jacobian** of the nonlinear dynamics (central differences, ε = 10⁻⁶), and checked the linear model against the nonlinear one by simulating a 0.001 rad tilt with no control. These checks found three problems:

1. **A bug in my own code.** A misplaced bracket meant the friction and force terms in ω̇ were not divided by D. The upright check (u = 0, v = 0, sin θ = 0) could not catch it, because those terms vanish there. Only the Jacobian check, which nudges v and u, revealed it.
2. **A sign inconsistency in Eq. 8.67d** of the book. The printed equation has `+ mL cos(θ) u`, while the book's own Code 8.2 has `− mL cos(θ) u`. Only the minus sign is consistent with the book's B matrix (Eq. 8.68) and with the physics (pushing the cart right at upright tips the pendulum away from the push).
3. **A sign error in A[1,2] of Eq. 8.68** (pendulum up). The book prints b·mg/M; differentiating the book's own Code 8.2, symbolically and numerically, gives −mg/M. With the printed value, the linear model predicts the cart moving in the *opposite* direction from the nonlinear model after a small tilt; with −mg/M the two agree. This changes the open-loop eigenvalues from the printed (0, −2.4311, −0.2336, 2.4648) to (0, −2.4674, −0.1665, 2.4339).

LQR is robust enough to stabilize the nonlinear system even with the printed A, which is likely why the book's figures are unaffected. (I checked the 1st edition; the 2nd edition may already correct these.)

---

## Roadmap

- **Module A: trajectory optimization from scratch.** Cart-pole swing-up by direct collocation in CasADi + IPOPT, with my own Lagrangian-derived dynamics, torque limits, and a study of how the initial guess affects success rate, solve time and cost (50+ runs each from zero, random, and constraint-violating guesses).
- **Module B: heat-flow trajectory optimization on a real arm.** Build ROAHM's MAGMA / Bring the Heat (PHLAME) code, reproduce one experiment, and run it on the public AgileX PiPER arm URDF with sphere obstacles.
- **Module C: safe, adaptive execution.** C1: linear time-varying MPC tracking the swing-up, solved as a QP with OSQP, with input limits and push disturbances. C2 (stretch): a control barrier function safety filter keeping the cart on the track. C3 (stretch): learning a 20% pole-mass error online with recursive least squares.

---

## References

- S. L. Brunton and J. N. Kutz, *Data-Driven Science and Engineering*, Cambridge University Press (1st ed.), Ch. 8 (Linear Control Theory), Sections 8.4 and 8.7.
- S. Brunton, *Control Bootcamp* lecture series (YouTube).
- R. Tedrake, *Underactuated Robotics*, course notes and lectures (MIT 6.832).
- S. Boyd and L. Vandenberghe, *Convex Optimization*, Cambridge University Press, and EE364A lectures.
- SciPy documentation: `scipy.integrate.solve_ivp`, `scipy.signal.place_poles`, `scipy.linalg.solve_continuous_are`.
