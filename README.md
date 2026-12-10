# plan-track-safe

**Plan, track, stay safe:** trajectory optimization, model predictive control and safety filters for underactuated robots, built from scratch in Python.

This repository is my self-study project for robotics research. It starts from basic simulation and linear control on the cart-pole and builds towards trajectory optimization (direct collocation), MPC tracking, safety filters and online model learning. Every result here can be rerun from the notebooks in this repo.

---

## Status

| Stage | What | Status |
|---|---|---|
| 1 | Pendulum: nonlinear vs. linearized simulation | ✅ Done |
| 2 | Cart-pole: dynamics, linearization, controllability, pole placement, LQR | ✅ Done |
| 3 | `CartPole` class, recoverable-angle study, animation | ✅ Done |
| 4 | CVXPY basics, LQR as a QP, MPC with a force limit | ✅ Done |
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
pip install numpy scipy matplotlib jupyter ipykernel cvxpy
```

Open the notebooks in VS Code or Jupyter and select the `.venv` kernel.

---

## Repository structure

```
plan-track-safe/
├── day02_numpy_basics.ipynb    # Python/NumPy exercises; pendulum eigenvalues, down vs. up
├── day03_pendulum.ipynb        # nonlinear vs. linearized pendulum
├── day04_cartpole_lqr.ipynb    # cart-pole: linearization, controllability, pole placement, LQR
├── day05_cartpole_class.ipynb  # reusable CartPole class; reproduces the Day 4 results
├── day06_recoverable_angle.ipynb  # how far LQR can recover with a force limit
├── day07_cvxpy_basics.ipynb    # CVXPY: least squares, a QP, a non-convex refusal, one-step MPC
├── day08_lqr_as_qp.ipynb       # 40-step QP planner; matches discrete LQR; plans within a force limit
├── day09_mpc.ipynb             # MPC with a 20 N limit vs. clipped LQR on the nonlinear cart-pole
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

## Result 3: How far can LQR recover with a real motor?

**Question.** LQR is designed on the model linearized about upright, and a real motor has a force limit. From how large a starting tilt can LQR still catch the pendulum?

**Setup.** Cart at x = 0, at rest, pendulum released at θ₀ = π + tilt, for tilts from 0.05 to 1.5 rad in steps of 0.05. Simulate 10 s on the nonlinear model with the force clipped to ±u_max. The pendulum counts as **caught** if it ends within 0.05 rad of upright and never tips more than 90° along the way. Two LQR designs with Q = I: aggressive (R = 0.0001) and gentle (R = 1).

**Result.** Largest tilt each design recovers from:

| Force limit | Aggressive LQR (R = 0.0001) | Gentle LQR (R = 1) |
|---|---|---|
| 50 N | 0.40 rad (23°) | 0.60 rad (34°) |
| 100 N | 0.60 rad (34°) | 0.90 rad (52°) |

![Recoverable angle with a 50 N force limit](results/recoverable_angle.png)

**Interpretation.** The gentle controller recovers from *larger* tilts than the aggressive one. R is the price LQR assigns to force: with R = 0.0001 force is nearly free, so LQR picks huge gains (1491 N per radian of tilt) and asks for about 750 N at a 0.5 rad tilt. With a 50 N motor it gets 7% of that, spends the recovery pinned at the limit, and the closed loop is no longer the one LQR designed. The gentle controller (154 N per radian) asks for about 77 N, is only mildly clipped, and behaves as designed. A larger motor helps both.

**Seen in motion,** both from the same 34° tilt with a 50 N motor:

| Gentle LQR (R = 1): caught | Aggressive LQR (R = 0.0001): falls |
|---|---|
| ![Gentle LQR catches the pendulum](results/cartpole_lqr.gif) | ![Aggressive LQR fails](results/cartpole_lqr_aggressive.gif) |

The aggressive controller spends 100% of the run at the ±50 N limit, and the pendulum falls and keeps spinning. The gentle controller catches it, but the cart drifts about 12 m along the track, because a cart-position gain of only 1 N/m barely cares where the cart ends up. A real track is finite: another limit a controller should know about.

**What this motivates.** Tuning R until the force happens to stay under the limit is guesswork. The fix is a controller that knows the limit when it plans: **MPC with the constraint |u| ≤ u_max inside the optimization** (next stage). Recovering from much larger tilts, or swinging up from hanging down, needs **trajectory optimization** (Module A).

---

## Result 4: MPC vs. clipped LQR with a 20 N motor

The Day 8 planner becomes a controller: every 0.05 s it measures the state, plans 40 pushes (2 s ahead) with |u| ≤ 20 N, applies only the first push, and re-plans. The planner predicts with the linearized Euler model; the plant is the full nonlinear cart-pole, solved with `solve_ivp`. Both controllers run in the same zero-order-hold loop (decide, hold the force for 0.05 s, repeat), so the comparison is fair.

| Starting tilt | MPC (20 N) | Clipped LQR (20 N) |
|---|---|---|
| 0.10 rad | caught | caught |
| 0.20 rad | caught | caught |
| 0.25 rad | **caught** | **fell** |
| 0.30 rad | fell | fell |

At 0.25 rad both controllers push at the full −20 N for the first second. MPC switches to braking at about 0.95 s; clipped LQR switches one step later, overshoots and loses the pole. One step of timing is the whole difference.

### Lesson: plan with the limit instead of clipping afterwards
LQR's gain was designed assuming any force is available, so it brakes late, expecting to stop the pole with a large force that the motor cannot deliver. MPC's look-ahead includes the limit, so it sees the overshoot coming and brakes early. Beyond about 0.3 rad no controller can recover with 20 N; the limit is physical, not a controller failure.

---

## Roadmap

- **Module A: trajectory optimization from scratch.** Cart-pole swing-up by direct collocation in CasADi + IPOPT, with my own Lagrangian-derived dynamics, torque limits, and a study of how the initial guess affects success rate, solve time and cost (50+ runs each from zero, random, and constraint-violating guesses).
- **Module B: heat-flow trajectory optimization on a real arm.** Build ROAHM's MAGMA / Bring the Heat (PHLAME) code, reproduce one experiment, and run it on the public AgileX PiPER arm URDF with sphere obstacles.
- **Module C: safe, adaptive execution.** C1: linear time-varying MPC tracking the swing-up, solved as a QP with OSQP, with input limits and push disturbances. C2 (stretch): a control barrier function safety filter keeping the cart on the track. C3 (stretch): learning a 20% pole-mass error online with recursive least squares.

---

## What I learned, day by day

I started this project with some C and no Python, control theory or optimization background. This log records what each day taught me.

### Day 1: Python from C
- **Environment:** isolated project environments with `python3 -m venv`, Jupyter notebooks in VS Code, git setup.
- **Python vs. C:** no type declarations (types belong to values, not variables); indentation replaces braces; `/` always returns a float while `//` floors; integers never overflow (`2**100` just works); strings are immutable; `a, b = b, a + b` swaps without a temporary.
- **Exercises (CS50P problem sets 0–1):**
  - Transform input exactly as much as needed: `.strip()` removes only leading and trailing spaces, while `"".join(s.split())` removes every space, which silently accepted wrong answers like `4 2`.
  - Boundaries matter: `<` vs. `<=` decided whether 7:00 counted as breakfast. The same mistake in a robot is a constraint that is off by one step.
  - Every path through an `if`/`elif` chain must set the variable it promises, or raise a clear error.
  - f-string formatting (`f"{x:.2f}"`) and the `if __name__ == "__main__":` guard, so files can be imported without running.

### Day 2: the cart-pole and NumPy
- **The cart-pole (Brunton B12):** four states (cart position, cart velocity, pole angle, pole angular velocity), one input (the force on the cart), and two fixed points: pole down (stable) and pole up (unstable). One input, more degrees of freedom than actuators: that is what *underactuated* means.
- **Python data structures:** lists, slicing (`a[1:4]`, `a[-1]`), list comprehensions, tuples, dictionaries, `enumerate` and `zip`.
- **NumPy:** arrays, slicing a state vector, `@` for matrix multiplication, `np.linalg.eig`. Vectorized operations replace explicit loops.
- **Eigenvalues tell you stability:** the pendulum linearized about the bottom has purely imaginary eigenvalues ±j√(g/L), meaning endless oscillation; about the top it has real eigenvalues ±√(g/L), and the positive one means any small tilt grows exponentially.

### Day 3: simulating dynamics
- **Any ODE can be written in first-order form** ẋ = f(t, x) by stacking position and velocity into the state. This is the form every solver expects.
- **`solve_ivp`:** the function takes the state and returns its rate of change; the solver chooses its own adaptive time steps, and `t_eval` only chooses where the answer is *reported* (by interpolation). Without `t_eval`, two simulations return different numbers of points and cannot be compared point by point.
- **`sol.y` layout:** one row per state, one column per time point, shape `(n_states, n_times)`.
- **Linearization is local:** sin θ ≈ θ is accurate near the expansion point and fails far from it (gap of 0.6° at 10°, 339° at 170°).
- **Solver tolerance matters** (`rtol`, `atol` set the allowed error per step). Loose defaults let error build up near an unstable point until the simulation broke energy conservation. Always sanity-check results against physics you already know.
- **Git:** `init`, `add`, `commit`, `push`, `.gitignore` for the virtual environment, personal access tokens.

### Day 4: linearization, controllability, LQR
- **Linearization is a first-order Taylor expansion:** A = ∂f/∂x and B = ∂f/∂u at the fixed point. By hand: substitute θ = π + φ, use sin θ ≈ −φ and cos θ ≈ −1, and drop products of small quantities.
- **Numerical Jacobian** (central differences) as an independent check on hand-derived A and B. It caught a bracket bug in my own dynamics and two sign errors in the textbook.
- **A check is only as good as the conditions it tests.** The upright check with u = 0 and v = 0 could not catch errors in terms that vanish there.
- **Controllability:** rank[B, AB, A²B, A³B] = n means the input can steer every state.
- **Pole placement vs. LQR:** both give u = −Kx. Pole placement lets me pick the closed-loop eigenvalues; LQR picks K to minimize ∫(xᵀQx + uᵀRu) dt, via the Riccati equation and K = R⁻¹BᵀP.
- **Q and R set a trade-off between speed and control effort.** Only their ratio matters (the cart-position gain is exactly √(Q/R)). Faster responses always cost larger forces, which a real actuator may not deliver.
- **Non-minimum-phase behaviour:** to move the cart right with the pole upright, the controller first pushes left.
- **Measuring performance:** settling time (within 2% of the target, for good) and peak force, instead of reading plots by eye.
- **Code habits:** keep related data together (store each controller's K with its result instead of matching names); define functions once and loop over variations instead of copying cells; Restart → Run All before every commit so saved outputs match the code.

### Day 5: packaging the model as a class
- **Classes:** a class is a template and each object is one thing made from it. `__init__` runs automatically when an object is created and stores its parameters on `self`, which means "this particular object". Methods are functions that belong to the object; Python fills in `self` from the object before the dot, so `cp.simulate(x0, ctrl)` runs `CartPole.simulate(cp, x0, ctrl)`.
- **Instance vs. class variables:** anything that belongs to one object goes in `__init__` as `self.something`. A list created at class level is shared by every object, so changing it through one object changes it for all.
- **The `CartPole` class** bundles the parameters with `dynamics()`, `linearize()` (the numerical Jacobian) and `simulate()`. A different model is now one line, for example `CartPole(m=1.2)` for a 20% heavier pole, with no global variables to edit.
- **Controllers as functions:** `simulate()` takes any function that maps a state to a force, so pole placement, LQR and later MPC all plug into the same simulation. An optional `u_max` clips the force to a real motor's limit.
- **A Python trap:** a `lambda` created inside a loop uses the loop variable's *final* value unless it is frozen with a default argument (`lambda x, K=K: -K @ (x - w_r)`).
- **Regression checks:** after restructuring code, rerun the old results through the new code and confirm they match. This caught the same missing-bracket bug in ω̇ a second time: B[3] came out as 2.0 instead of 0.1, and every downstream number was wrong.
- **What to know about code you didn't write line by line:** what each function takes and what it returns, and what the result should look like. That is enough to use it and to notice when it is wrong.

### Day 6: actuator limits
- **Gains are newtons per unit of error.** Each entry of K says how hard the controller pushes for each unit of error in one state.
- **R is the price of force in the LQR cost.** Cheap force (small R) gives large gains and aggressive control; expensive force gives small gains and gentle control.
- **LQR's optimality and stability guarantee assumes the commanded force is delivered.** When the force is clipped, the real closed loop differs from the designed one, and an aggressive design can do worse than a gentle one.
- **Defining a function is not running it.** `def make_gif(...)` only tells Python what the function means; nothing happens until it is called. Define each function once and call it as many times as needed, instead of copying the definition.
- **Animating with Matplotlib:** `FuncAnimation` redraws the figure frame by frame and `PillowWriter` saves it as a GIF. With `set_aspect("equal")`, the figure size has to match the shape of the scene, or the drawing shrinks into a thin strip.
- **Boolean indexing:** a True/False array filters another array (`tilts[ok]` keeps only the caught tilts).
- **Rewriting code from understanding** (instead of copying it) is slower but made the class and the simulation loop much clearer.

### Day 7: CVXPY and a first taste of MPC
- **Stating a problem instead of solving it by hand:** in CVXPY I declare a variable, an objective and constraints, and the solver finds the answer. Least squares for a noisy line matched `np.polyfit` exactly (a = 1.8863, b = 2.1379), and the tiny QP (minimize (x−3)² subject to x ≤ 1) gave x = 1 and value 4, as I worked out on paper.
- **DCP rules decide what CVXPY accepts.** `x**2 == 1` is refused: x² is convex, but an equality constraint must have affine sides. The set {−1, +1} is not convex, so the solver cannot guarantee a global answer.
- **One-step MPC:** discretize the linearized cart-pole (A_d = I + dt·A, B_d = dt·B, dt = 0.05 s), then choose the single force u that minimizes ‖x_next‖² + R·u² subject to |u| ≤ u_max. A 50 N limit changes nothing because it never binds; a 0.2 N limit binds and clips the force.
- **One step is not enough:** the force reaches the pole angle only through the velocity, so after one step the tilt is unchanged (0.200 rad) however hard I push. MPC needs a horizon of several steps to see the effect of a force.
- **Debugging notes:** `cp.Problem(objective, constraints)` takes the constraints *outside* `cp.Minimize(...)`. Forgetting `+ dt * A` froze the model, so u came out exactly 0 for every limit. Printing `np.shape(...)` of every matrix found a scalar where a (4, 1) matrix should be.

### Day 8: LQR as a QP, and planning within a force limit
- **Discretization:** a computer chooses a force every dt = 0.05 s, so the model ẋ = Ax + Bu becomes a step rule, x_next = (I + dt·A)x + (dt·B)u (Euler's method). In this step rule the tilt row contains no u: a push changes the velocities first and the tilt only one step later.
- **Looking ahead:** the step rule predicts the future, so the computer can choose a whole sequence of pushes by scoring the predicted trajectory. I planned 40 pushes (2 s, about the time the pole takes to fall or recover), minimizing Σ(xᵀQx + R·u²) over the horizon.
- **A QP:** a quadratic objective (a bowl, because Q ⪰ 0 and R > 0) with linear constraints (the step rule, written 40 times, and the force limit). A convex bowl has one bottom, so the solver finds the global best plan.
- **Terminal cost:** the plan ends at 2 s but the pole does not, so the last state carries xᵀPx, where P comes from the discrete Riccati equation and is the cost of acting optimally forever after.
- **Check against LQR:** with that terminal cost, the QP's first push equals the discrete LQR push −K·x₀: both −95.985759 N, difference 1.2 × 10⁻⁹. LQR is the unconstrained special case of this QP.
- **Adding a limit is one line:** with |u| ≤ 20 N the plan pushes at exactly −20 N for the first several steps and the tilt recovers more slowly. LQR is a fixed formula and has nowhere to put this rule; the QP plans around it instead of being clipped afterwards.
- **Next step (MPC):** the plan comes from a linear prediction, so the real nonlinear system drifts from it. Re-planning from the measured state every step and applying only the first push turns this planner into model predictive control.
- **Debugging notes:** the default solver warned "solution may be inaccurate" on the limited problem and returned a wrong first state; switching to `solver=cp.CLARABEL` fixed it.

### Day 9: model predictive control
- **MPC is the QP planner in a loop:** measure the state, convert it to deviation from upright (θ − π), plan 40 pushes with the force limit, apply only the first push for 0.05 s, throw the rest of the plan away, and repeat. Re-planning from the measured state corrects for the gap between the linear prediction and the nonlinear plant.
- **The controller returns a force, not a state:** the physics produces the next state.
- **Zero-order hold:** a real controller decides once per step and holds the force. My `simulate()` asks the controller for a force at every internal `solve_ivp` evaluation, which is fine for u = −Kx but would solve hundreds of QPs per step for MPC, so I wrote a loop that integrates 0.05 s at a time with the force held.
- **Why MPC wins:** clipped LQR is not short-sighted (it asks for over 100 N at 0.25 rad); it plans as if force were unlimited and the clip spoils the plan. MPC plans knowing it has only 20 N, so it starts braking earlier.
- **The limit is physical:** at 0.3 rad both controllers lose the pole. A better controller widens the recoverable range only up to what the motor can physically do.

---

## References

- S. L. Brunton and J. N. Kutz, *Data-Driven Science and Engineering*, Cambridge University Press (1st ed.), Ch. 8 (Linear Control Theory), Sections 8.4 and 8.7.
- S. Brunton, *Control Bootcamp* lecture series (YouTube).
- R. Tedrake, *Underactuated Robotics*, course notes and lectures (MIT 6.832).
- S. Boyd and L. Vandenberghe, *Convex Optimization*, Cambridge University Press, and EE364A lectures.
- SciPy documentation: `scipy.integrate.solve_ivp`, `scipy.signal.place_poles`, `scipy.linalg.solve_continuous_are`.
