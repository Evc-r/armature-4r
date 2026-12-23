# Armature 4R

**An interactive laboratory for differential inverse kinematics and MIT 18.06 linear algebra.** Move a four-link planar robot, inspect its matrices, and compare four ways to convert a two-dimensional tool command into four joint rates.

## Run locally

Use Python 3.11–3.14 in this repository. The interface runs locally with PySide6 and PyQtGraph.

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe main.py
```

On macOS or Linux use `.venv/bin/python` in place of `.venv\Scripts\python.exe`. Run `python -m pytest -q` and `python benchmark.py` in the activated environment for regression tests and numerical trials.

![Desktop application](desktop.png)

## Working with the lab

Drag the target or either circular obstacle. Choose Draw to trace a closed path. Step advances 1/120 second. Straight pose exposes a rank-one Jacobian. Select null-space optimization and change posture to explore redundancy. Compare holds the current goal fixed for all four solvers.

The left panel scrolls. Drag the pane dividers to expand the matrices or results. Export CSV writes the results table. The comparison plot uses orange, violet, blue, teal and navy in method order.

## Architecture

`main.py` connects native input and rendering to the in-process `engine.Session`. The Qt timer advances the simulation. `desktop.py` supplies widgets, plotting and a background comparison worker. Each comparison uses independent simulation state. `settings.json` stores defaults. The tests include numerical fixtures and offscreen Qt interactions.

## Kinematic model

The robot has four revolute joints and link lengths 0.36, 0.31, 0.25 and 0.18 m. The base is fixed. Angles are relative and positive counterclockwise. Only tool position is constrained. With homogeneous column coordinates, rotation followed by translation along the rotated x-axis gives

$$
A_i = \begin{bmatrix}
\cos q_i & -\sin q_i & L_i\cos q_i \\
\sin q_i & \cos q_i & L_i\sin q_i \\
0 & 0 & 1
\end{bmatrix},\qquad T_{0i}=A_1\cdots A_i.
$$

Multiplying by the local origin extracts the last column. A small rotation of joint $i$ moves the tip perpendicular to its displacement from pivot $p_{i-1}$. Differentiating gives

$$
J_i=\begin{bmatrix}-(p_y-p_{i-1,y}) \\ p_x-p_{i-1,x}\end{bmatrix},
\qquad \dot p=J\dot q,\qquad J\in\mathbb R^{2\times4}.
$$

The four columns are necessarily dependent. At rank two they span the plane, leaving two independent joint motions in the kernel. At full extension the columns are parallel, leaving one instantaneous tool direction and three kernel directions. Instantaneous freedom need not integrate into a finite equal-position motion.

### Singular system from first principles

Write $G=JJ^T$. Rotating the two rows through $\theta=\tfrac12\operatorname{atan2}(2G_{12},G_{11}-G_{22})$ diagonalizes this symmetric matrix. The corresponding orthonormal eigenvectors form $U$. Compute $\sigma_i=\lVert J^Tu_i\rVert$ directly and normalize each nonzero vector to get $v_i$. Pivoted Gram–Schmidt completes an orthonormal basis of joint space.

$$
J=U\Sigma V^T,\qquad J^+=\sum_{\sigma_i>10^{-9}\sigma_1}\frac{v_i u_i^T}{\sigma_i}.
$$

The manipulability ellipse maps the unit joint-rate ball into tool velocities. Its principal directions are the eigenvectors of $G$ with eigenvalues $\sigma_i^2$. The drawing scales velocity by 0.235 s. Conditioning is $\kappa=\sigma_1/\sigma_2$. The dashboard warns above 30 and reports infinity at numerical rank loss.

### Four update laws

Let $e=p_{goal}-p$ and $b=Ke$. Each method computes a velocity before speed limiting.

| Controller | Joint velocity | Derivation |
|---|---|---|
| Transpose | $J^Tb$ | The gradient of half the squared position error is $-J^Te$. Descent gives tool response proportional to $JJ^Te$, so small singular directions converge slowly. |
| Moore–Penrose | $J^+b$ | Project onto accessible directions and divide each coefficient by its stretch. The residual is orthogonal to the column space. Zero kernel coefficients minimize joint norm among least-squares solutions. |
| Damped least squares | $J^T(JJ^T+\lambda^2I)^{-1}b$ | Penalize squared joint speed by $\lambda^2$ in the least-squares objective. Differentiation gives the normal equations. In singular coordinates the gain becomes $\sigma/(\sigma^2+\lambda^2)$, bounded by $1/(2\lambda)$. |
| Redundant control | $J^+b+Nz$ | With $N=I-J^+J$, the Penrose identities imply $N^2=N$, $N^T=N$ and $JN=0$. Adding the projected preference preserves instantaneous tool velocity. |

The secondary preference combines a J1 bias, quadratic inward rates beyond 72% of each joint limit, and repulsion from circular obstacles. For each link the closest point is the clamped projection of the disk center onto the segment. With clearance $d$ including 35 mm link padding and outward normal $n$, add $90\max(0,0.12-d)J_{closest}^T n$. This is descent on a squared clearance deficit. A common weight scales the preference.

The integrator uniformly scales requested velocities to the speed cap, takes an Euler step and clamps joints to ±170°. At rank one with a stalled inward request it seeds a small kernel bend to break symmetry. Hard clipping and finite integration can introduce tool drift. Local avoidance can fail at conflicting goals, blocked postures and local minima. The arm models kinematics only. It has no torque dynamics, self-collision checks or guaranteed collision-free planner.

## Reproducible results

Reference trial from **[112°, −77°, −75°, 25°]** to **[0.67, 0.46] m**. All methods use gain 9, a 2.4 rad/s cap and 720 updates at 120 Hz. Damping is 0.12. Default obstacle and limit terms are enabled for redundant control. Time is the first sample within 1 mm. Travel sums the Euclidean norms of joint increments over the full six seconds.

| Solver | First hit (s) | Final error (mm) | Travel (rad) | Peak requested (rad/s) | Capped steps |
|---|---:|---:|---:|---:|---:|
| Transpose | 5.575 | 0.68182 | 0.650 | 0.917 | 0 |
| Pseudoinverse | 0.608 | <0.00001 | 0.628 | 3.597 | 8 |
| Damped | 0.675 | <0.00001 | 0.628 | 3.296 | 6 |
| Null space | 0.608 | 0.00006 | 1.119 | 3.471 | 8 |

The null-space method matched the pseudoinverse's first hit while spending additional joint travel on clearance. In the separate obstacle test a disk at [−0.18, 0.22] m with radius 0.07 m initially overlaps the padded arm by 20.5 mm. After one second the gap is 76.8 mm and endpoint error is 0.0064 mm.

**Near-singular stress trial.** Starting at [0, 0.00001, 0, 0] rad toward [0.8, 0.1] m produces an initial condition number near 627,249. The pseudoinverse requests a peak of 798,142 rad/s before limiting. Damping reduces that peak to 6.87 rad/s, with first hit increasing from 0.825 to 0.908 s. Peak demand, saturation count and worst conditioning expose sensitivity. These measurements characterize the selected trials and do not prove stability for every pose.
