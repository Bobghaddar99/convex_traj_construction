# Convex Optimization — 5 Mixed Exam-Prep Problems (with solutions)

Built from Practice Problem Sets 1–6. Each problem mixes several topics from the sets.
Try the questions first; full solutions are at the end.

---

## Questions

### Problem 1 — Halfspaces, balls and hyperplane distances  *(Sets 1, 2)*
Let $a = (0,0)$ and $b = (3,0)$ in $\mathbf{R}^2$, and for $0 \le \theta \le 1$ define
$$S_\theta = \{x \mid \|x-a\|_2 \le \theta\,\|x-b\|_2\}.$$

1. For $\theta = 1$, write $S_1$ in the form $\{x \mid c^Tx \le d\}$.
2. For $\theta = \tfrac12$, show $S_{1/2}$ is convex and find its center and radius.
3. Is $\{x \mid \|x-a\|_2 \ge \tfrac12\|x-b\|_2\}$ convex? Justify.
4. Find the distance between the boundary hyperplane of $S_1$ and the hyperplane $\{x \mid 2x_1 = 7\}$.
5. Now let $x_0, x_1, \dots, x_K \in \mathbf{R}^n$. Show that the Voronoi region
   $V = \{x \mid \|x-x_0\|_2 \le \|x-x_i\|_2,\ i=1,\dots,K\}$ is a polyhedron, writing it as $\{x \mid Ax \preceq b\}$.

### Problem 2 — Cones, dual cones and generalized inequalities  *(Sets 2, 3)*
Let $A = \begin{bmatrix}1 & 1\\ 0 & 1\end{bmatrix}$ and $K = \{Ax \mid x \succeq 0\} \subseteq \mathbf{R}^2$.

1. Describe $K$ in polar coordinates ($\alpha \le \phi \le \beta$).
2. Show that, for any $A \in \mathbf{R}^{m\times n}$, the dual of $\{Ax \mid x\succeq 0\}$ is $\{y \mid A^Ty \succeq 0\}$. Compute $K^*$ for the $A$ above and give its angular range.
3. Is $K$ proper? Justify each of the four conditions.
4. Decide: is $(2,1) \preceq_K (5,3)$? Is it a strict inequality? Are $(0,0)$ and $(1,2)$ comparable?
5. For which $t$ is $X(t) = \begin{bmatrix} t & 1 & 0\\ 1 & t & 1\\ 0 & 1 & t\end{bmatrix} \succeq 0$? Use principal minors and check with eigenvalues.

### Problem 3 — Composition rules: convex, concave, or neither?  *(Sets 4, 5)*
Decide whether each function is convex, concave, or neither, and justify.

1. $f(x) = \big(\max\{\max_{i} (a_i^Tx + b_i),\,0\}\big)^2$ on $\mathbf{R}^n$. Then show that $g(x) = (\max\{x,-1\})^2$ on $\mathbf{R}$ is **not** convex, and explain which rule fails.
2. $f(x,t) = -\log(t^2 - x^Tx)$ on $\{(x,t) \mid t > \|x\|_2\}$.
3. $f(x) = -\big(\sum_{i=1}^n \sqrt{x_i}\big)^2$ on $\mathbf{R}^n_{++}$.
4. $f(x) = \|x\|_1 - \|x\|_\infty$ on $\mathbf{R}^2$.
5. $f(x) = \dfrac{\|Ax+b\|_2^2}{c^Tx+d}$ on $\{x \mid c^Tx + d > 0\}$.

### Problem 4 — Matrix functions by restriction to a line  *(Sets 4, 6)*
1. Show $f(X) = -\log\det X$ is convex on $\mathbf{S}^n_{++}$.
2. Show $f(X) = \operatorname{tr}(X^{-1})$ is convex on $\mathbf{S}^n_{++}$.
3. Let $g(x) = \operatorname{tr}\big((I + xA_1)^{-1}\big)$ with $A_1 = \operatorname{diag}(1,-1)$. Find the domain of $g$, write $g$ explicitly, check convexity with $g''$, and find its minimum.
4. Show that $F(X) = X^{-1}$ is **matrix convex** on $\mathbf{S}^n_{++}$.

### Problem 5 — Conjugates, quasiconvexity, log-concavity  *(Set 6 + Problem 1)*
1. Let $f(x) = \sum_{i=1}^r x_{[i]}$ (sum of the $r$ largest entries) on $\mathbf{R}^n$, with $1 \le r < n$. Show that
   $$f^*(y) = \begin{cases} 0 & 0 \preceq y \preceq \mathbf{1},\ \mathbf{1}^Ty = r\\ \infty & \text{otherwise.}\end{cases}$$
   (For $r=1$ this is the conjugate of $\max_i x_i$.)
2. With $a=(0,0)$, $b=(3,0)$ from Problem 1, let $h(x) = \|x-a\|_2/\|x-b\|_2$ on $D = \{x \mid \|x-a\|_2 \le \|x-b\|_2\}$. Show $h$ is quasiconvex. Is it convex?
3. Show $F(x) = \prod_{i=1}^n \dfrac{e^{x_i}}{1+e^{x_i}}$ is log-concave on $\mathbf{R}^n$. Is $F$ concave?

---

## Solutions

### Solution 1

**1.** Square both sides (norms are nonnegative):
$$\|x-a\|_2^2 \le \|x-b\|_2^2 \iff -2a^Tx + a^Ta \le -2b^Tx + b^Tb \iff 2(b-a)^Tx \le b^Tb - a^Ta.$$
With $a=0$, $b=(3,0)$: $6x_1 \le 9$, so $S_1 = \{x \mid x_1 \le 3/2\}$, with $c = (6,0)$, $d = 9$. Its boundary is the perpendicular bisector of $a$ and $b$.

**2.** Square both sides:
$$(1-\theta^2)x^Tx - 2(a-\theta^2 b)^Tx + (a^Ta - \theta^2 b^Tb) \le 0.$$
Divide by $1-\theta^2 > 0$ and complete the square:
$$\|x - x_0\|_2^2 \le R^2,\qquad x_0 = \frac{a-\theta^2 b}{1-\theta^2},\qquad R^2 = \|x_0\|_2^2 + \frac{\theta^2\|b\|_2^2 - \|a\|_2^2}{1-\theta^2}.$$
With $\theta = 1/2$: $x_0 = \dfrac{(0,0) - \tfrac14(3,0)}{3/4} = (-1, 0)$ and $R^2 = 1 + \dfrac{9/4}{3/4} = 4$, so $R = 2$.
A Euclidean ball is convex.
*Check:* on the $x_1$-axis the boundary points are $x_1 = 1$ (distance 1 vs 2) and $x_1 = -3$ (distance 3 vs 6). Their midpoint is $-1$ and the half-distance is $2$. ✓

**3.** No. It is the complement of the open ball, $\{x \mid \|x-x_0\|_2 \ge 2\}$. The points $(1,0)$ and $(-3,0)$ belong to it, but their midpoint $(-1,0)$ does not.

**4.** Write both hyperplanes with the same normal: $6x_1 = 9$ and $6x_1 = 21$. The distance is $|b_1-b_2|/\|a\|_2 = |9-21|/6 = 2$. (Directly: $x_1 = 1.5$ and $x_1 = 3.5$.)

**5.** As in part 1, $\|x-x_0\|_2 \le \|x-x_i\|_2 \iff 2(x_i-x_0)^Tx \le x_i^Tx_i - x_0^Tx_0$. So $V$ is an intersection of $K$ halfspaces, i.e. a polyhedron, with
$$A = 2\begin{bmatrix}(x_1-x_0)^T\\ \vdots\\ (x_K-x_0)^T\end{bmatrix},\qquad b = \begin{bmatrix}x_1^Tx_1 - x_0^Tx_0\\ \vdots\\ x_K^Tx_K - x_0^Tx_0\end{bmatrix}.$$

---

### Solution 2

**1.** $K$ is the conic hull of the columns $(1,0)$ (angle $0^\circ$) and $(1,1)$ (angle $45^\circ$):
$$K = \{(r\cos\phi, r\sin\phi) \mid r \ge 0,\ 0^\circ \le \phi \le 45^\circ\}.$$

**2.** $y \in K^* \iff y^T(Ax) = (A^Ty)^Tx \ge 0$ for all $x \succeq 0$. Taking $x = e_i$ gives $(A^Ty)_i \ge 0$ for every $i$. Conversely, if $A^Ty \succeq 0$, then $(A^Ty)^Tx \ge 0$ for every $x\succeq 0$. So $K^* = \{y \mid A^Ty \succeq 0\}$.
Here $A^Ty = (y_1,\ y_1+y_2)$, so $K^* = \{y \mid y_1 \ge 0,\ y_1 + y_2 \ge 0\}$.
In angles, $y_1\ge0$ gives $[-90^\circ, 90^\circ]$ and $y_1+y_2 \ge 0$ gives $[-45^\circ, 135^\circ]$. Intersecting them gives $K^*$: $-45^\circ \le \phi \le 90^\circ$.
This matches the general rule for a pie-slice $[\alpha,\beta]$: $K^* = [\beta - 90^\circ,\ \alpha + 90^\circ]$.

**3.** Yes, $K$ is proper:
* **Convex:** it is the image of the convex cone $\mathbf{R}^2_+$ under a linear map.
* **Closed:** it is finitely generated (a polyhedral cone).
* **Solid:** for example, $(2,1) \in \operatorname{int} K$.
* **Pointed:** the opening is $\beta - \alpha = 45^\circ < 180^\circ$, so $K$ contains no line. Equivalently, $A$ is invertible, so $Ax \succeq_K 0$ and $-Ax \succeq_K 0$ force $x \succeq 0$ and $x\preceq 0$, which gives $x=0$.

**4.** Because $A$ is invertible, $u \preceq_K v \iff A^{-1}(v-u) \succeq 0$, with $A^{-1} = \begin{bmatrix}1 & -1\\0 & 1\end{bmatrix}$.
* $v-u = (3,2)$, so $A^{-1}(3,2) = (1, 2) \succ 0$. Hence $(2,1) \prec_K (5,3)$, and the inequality is **strict**: the difference lies in $\operatorname{int}K$ (angle $\approx 33.7^\circ \in (0^\circ, 45^\circ)$).
* $(1,2) - (0,0)$ gives $A^{-1}(1,2) = (-1, 2) \not\succeq 0$, and the reverse $(1,-2) \not\succeq 0$. The points are **incomparable**, which shows that $\preceq_K$ is only a *partial* order.

**5.** $X \succeq 0$ if and only if **all** principal minors are $\ge 0$ (leading minors alone are not enough):
* $1\times1$: $t \ge 0$.
* $2\times2$: $\{1,2\}$: $t^2-1$; $\{1,3\}$: $t^2$; $\{2,3\}$: $t^2-1$. This needs $t \ge 1$.
* $3\times3$: $\det X = t(t^2-1) - 1\cdot(t - 0) = t^3 - 2t = t(t^2-2) \ge 0$. This needs $t \ge \sqrt2$.

So $X(t) \succeq 0 \iff t \ge \sqrt2$.
*Check:* the tridiagonal matrix has eigenvalues $t,\ t\pm\sqrt2$. The smallest is $t - \sqrt2 \ge 0$. ✓

---

### Solution 3

**1. Convex.** $g(x) = \max_i(a_i^Tx+b_i)$ is convex, as a pointwise max of affine functions. $h(y) = (\max\{y,0\})^2$ is convex **and nondecreasing**. So $f = h\circ g$ is convex.
*Counterexample:* $g(x) = (\max\{x,-1\})^2$ has $g(-2) = 1$, $g(0) = 0$, $g(-1) = 1 > \tfrac12\big(g(-2)+g(0)\big) = \tfrac12$. So it is not convex. The rule fails because the outer function $y\mapsto y^2$ is **not nondecreasing** where the inner function takes negative values.

**2. Convex.** On the domain $t>0$, write
$$f(x,t) = -\log t - \log\big(t - x^Tx/t\big).$$
$-\log t$ is convex. $x^Tx/t$ is the perspective of $x^Tx$, so it is convex. Then $t - x^Tx/t$ is concave and positive. $-\log$ is convex and decreasing, and convex-decreasing composed with concave is convex.

**3. Convex.** From Set 4 (Problem 3.17) with $p = 1/2$: $\big(\sum x_i^{p}\big)^{1/p} = \big(\sum\sqrt{x_i}\big)^2$ is concave on $\mathbf{R}^n_{++}$. Its negative is convex.

**4. Neither.** For $n=2$, $f(x) = \min\{|x_1|,|x_2|\}$.
* Not convex: $f(1,0) = f(0,1) = 0$, but $f(\tfrac12,\tfrac12) = \tfrac12 > 0$.
* Not concave: $f(1,1) = f(-1,-1) = 1$, but $f(0,0) = 0 < 1$.

Lesson: a difference of convex functions is generally neither.

**5. Convex.** $f(x) = g(Ax+b,\ c^Tx+d)$ with $g(y,t) = y^Ty/t$, which is the perspective of $y^Ty$ and so convex on $t>0$. Composition with an affine map preserves convexity.
(Directly: $\nabla^2 g = \begin{bmatrix} I/t & -y/t^2\\ -y^T/t^2 & y^Ty/t^3\end{bmatrix}$ and $[v;w]^T\nabla^2 g\,[v;w] = \|tv - yw\|_2^2/t^3 \ge 0$.)

---

### Solution 4

For each part, take $Z \succ 0$ and $V \in \mathbf{S}^n$, restrict to the line $Z + tV$ where $Z + tV \succ 0$, and let $\lambda_i$ be the eigenvalues of $Z^{-1/2}VZ^{-1/2} = Q\Lambda Q^T$. Then $Z + tV = Z^{1/2}(I + tZ^{-1/2}VZ^{-1/2})Z^{1/2}$ and $1 + t\lambda_i > 0$.

**1.** $g(t) = -\log\det(Z+tV) = -\log\det Z - \sum_i \log(1+t\lambda_i)$, so
$$g''(t) = \sum_i \frac{\lambda_i^2}{(1+t\lambda_i)^2} \ge 0.$$
Therefore $f$ is convex.

**2.**
$$g(t) = \operatorname{tr}\big(Z^{-1/2}Q(I+t\Lambda)^{-1}Q^TZ^{-1/2}\big) = \operatorname{tr}\big(Q^TZ^{-1}Q\,(I+t\Lambda)^{-1}\big) = \sum_i \frac{(Q^TZ^{-1}Q)_{ii}}{1+t\lambda_i}.$$
Each coefficient $(Q^TZ^{-1}Q)_{ii} > 0$, because $Z^{-1}\succ0$. Each $1/(1+t\lambda_i)$ is convex where it is positive. A nonnegative sum of convex functions is convex, so $g$ is convex for every line, and $\operatorname{tr}X^{-1}$ is convex.

**3.** $I + xA_1 = \operatorname{diag}(1+x,\ 1-x) \succ 0 \iff -1 < x < 1$. On that domain
$$g(x) = \frac1{1+x} + \frac1{1-x} = \frac{2}{1-x^2},\qquad g''(x) = \frac{2}{(1+x)^3} + \frac{2}{(1-x)^3} > 0.$$
So $g$ is convex, as part 2 predicts, since $g$ is the composition of $\operatorname{tr}X^{-1}$ with an affine map. $g'(x) = 4x/(1-x^2)^2 = 0$ at $x=0$, so the minimum is $g(0) = 2$.

**4.** Matrix convexity means $\theta X^{-1} + (1-\theta)Y^{-1} - (\theta X + (1-\theta) Y)^{-1} \succeq 0$. This holds if and only if $v^TX^{-1}v$ is convex in $X$ for every $v \in \mathbf{R}^n$. By the Schur complement,
$$v^TX^{-1}v \le s \iff \begin{bmatrix} X & v\\ v^T & s\end{bmatrix} \succeq 0 \qquad (X \succ 0).$$
The right-hand side is an LMI in $(X,s)$, so the epigraph is convex and $v^TX^{-1}v$ is convex. Hence $X^{-1}$ is matrix convex on $\mathbf{S}^n_{++}$.

---

### Solution 5

**1.** $f^*(y) = \sup_x\big(y^Tx - f(x)\big)$. Rule out each bad case with a ray that sends the value to $\infty$:
* **Some $y_k < 0$:** take $x = -te_k$. Since $r<n$, $f(x) = 0$, and $y^Tx - f(x) = -ty_k \to \infty$.
* **Some $y_k > 1$:** take $x = te_k$. Then $f(x) = t$, and $y^Tx - f(x) = t(y_k-1)\to\infty$.
* **$\mathbf{1}^Ty \ne r$:** take $x = \pm t\mathbf{1}$. Then $f(x) = \pm rt$, so $y^Tx - f(x) = \pm t(\mathbf{1}^Ty - r)$. Choosing the sign makes it $\to\infty$.
* **Remaining case $0\preceq y\preceq\mathbf{1}$, $\mathbf{1}^Ty = r$:** the linear function $y\mapsto y^Tx$ over this polytope is maximized at a vertex. The vertices are the 0/1 vectors with exactly $r$ ones, so $y^Tx \le \sum_{i=1}^r x_{[i]} = f(x)$. Hence $y^Tx - f(x) \le 0$, with equality at $x=0$, and $f^*(y) = 0$.

For $r = 1$ this gives the indicator of the probability simplex, as in Set 6, Problem 3.36(a).

**2.** For $\alpha \ge 1$, the sublevel set $\{x\in D \mid h(x)\le\alpha\} = D$, the halfspace $x_1 \le 3/2$ from Problem 1.1, which is convex. For $0\le\alpha<1$ it equals $S_\alpha$, a Euclidean ball by Problem 1.2, which is convex. For $\alpha<0$ it is empty. All sublevel sets are convex, so **$h$ is quasiconvex**.
**It is not convex.** On the $x_1$-axis with $x_1 \le 0$, $h = |x_1|/(3 - x_1)$. Then $h(-3) = 0.5$, $h(-9) = 0.75$, and $h(-6) = 6/9 \approx 0.667 > \tfrac12(0.5+0.75) = 0.625$.

**3.** $\log F(x) = \sum_i \big(x_i - \log(1+e^{x_i})\big)$. Each $\log(1+e^{x_i}) = \log(e^0 + e^{x_i})$ is a log-sum-exp composed with an affine map, so it is convex. Then $x_i - \log(1+e^{x_i})$ is concave, and so is the sum. Hence $F$ is **log-concave**.
$F$ is **not concave**. For $n=1$, $\sigma(x) = e^x/(1+e^x)$ has $\sigma''(x) = \sigma(1-\sigma)(1-2\sigma) > 0$ for $x<0$. Log-concave does not imply concave. Since $\sigma$ is monotone, it is quasilinear, so it is both quasiconvex and quasiconcave.

---

### What each problem covers
| Problem | Topics from the practice sets |
|---|---|
| 1 | Voronoi halfspaces (2.7, 2.9), distance between hyperplanes (2.5), the ball set (2.12g) |
| 2 | Dual of $\{Ax\mid x\succeq0\}$ (2.32), cones in $\mathbf{R}^2$ (2.29), generalized inequalities (2.30), PSD cone via minors (2.28) |
| 3 | Composition rules (3.22), perspective (3.23), $p$-norm-type means (3.17), pointwise max (3.21) |
| 4 | Restriction to a line: log-det and $\operatorname{tr}X^{-1}$ (3.18), affine composition (3.20), matrix convexity (3.57) |
| 5 | Conjugate of max (3.36), quasiconvexity via sublevel sets (3.2, 3.42), log-concavity (3.49) |
