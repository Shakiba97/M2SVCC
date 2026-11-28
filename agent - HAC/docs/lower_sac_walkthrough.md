# `hrl/lower/sac.py`, line by line

Study notes on the lower-level SAC. Line numbers refer to
[`hrl/lower/sac.py`](../hrl/lower/sac.py) as of 25 Nov 2026 (after the asymmetric action range
was added and tau_clear was dropped from S_lower); they shift if the file changes.

## Overview: what this file is for

This file is the **brain of the CAVs**. Every 0.5 s, each CAV in the control zone asks it: *"given my
situation, how much should I accelerate?"* The answer is one number between −4.5 and +3 m/s². All CAVs
share **one** brain: each asks the same brain, but describes its own situation.

The file also holds **how that brain learns from experience**. The learning method is **SAC (Soft
Actor-Critic)**. It has five pieces:

| Piece | Everyday name | What it does |
|---|---|---|
| **Actor** | the driver | Takes the situation and picks an acceleration. This is the part we want in the end. |
| **Critics q1, q2** | two judges | Take a situation **and** an acceleration and estimate "how much total reward will follow if I do this here". That number is called a **Q-value**. There are two, and the code trusts the more pessimistic one so it doesn't fool itself. |
| **Target critics q1_t, q2_t** | slow copies of the judges | Used to compute the "correct answer" that the judges are trained toward. They change slowly so that answer doesn't jump around. |
| **α (alpha)** | curiosity knob | How much the actor is rewarded for being random, which means trying new things. It adjusts itself. |
| **Replay buffer** | memory | Stores past experiences (situation, action, reward, next situation, done) so each one can be reused many times. |

The learning loop in one sentence: the critics learn to predict rewards from the memory, the actor
learns to pick actions the critics rate highly (plus a small bonus for randomness), and α keeps that
randomness at a target level.

**Who uses this file:**
- [hac_loop.py:223-226](../hrl/hac_loop.py#L223-L226): every step, calls `random_action` (for the
  first 5000 experiences) or `act`.
- [hac_loop.py:214](../hrl/hac_loop.py#L214): stores each CAV's experience with
  `self.lower.buffer.add_batch(...)`. The stored action is the actor's request **before** the CBF
  changed it.
- [hac_loop.py:267-270](../hrl/hac_loop.py#L267-L270): calls `update` once per step, once the memory
  holds 5000 experiences.
- [runner.py](../hrl/runner.py): `save_checkpoint` and `load_checkpoint` call `state_dict` and
  `load_state_dict`.

---

## Background you need first

- **Tensor.** PyTorch's version of an array, meaning a table of numbers. It works like a numpy array,
  but it can also remember how it was computed. A tensor of shape (256, 19) is 256 rows of 19 numbers.
- **Neural network.** A function with many adjustable numbers, called **weights**. Training means
  nudging the weights so the output gets better.
- **Loss.** One number saying how wrong the network is. Lower is better.
- **Gradient.** For each weight, it says which direction, and how much, the loss would change if you
  nudged that weight. PyTorch computes all of them for you with `loss.backward()`.
- **Optimizer (Adam).** Uses the gradients to nudge each weight a small step "downhill", toward a
  lower loss. The step size is the **learning rate**, `lr = 3e-4` = 0.0003. Adam is a popular version
  that adapts the step size for each weight.

**The three-line training ritual** appears three times in this file:
```python
opt.zero_grad()   # erase old gradients (PyTorch adds new ones on top of old ones otherwise)
loss.backward()   # compute new gradients
opt.step()        # nudge the weights this optimizer owns
```

---

## Lines 1–9: imports

| Line | Code | Meaning |
|---|---|---|
| 1 | `"""Lower SAC ..."""` | A **docstring**: a description of the file, ignored when the code runs. |
| 2 | `import math` | Python's built-in maths, for plain numbers (`math.log`, `math.pi`). |
| 4 | `import numpy as np` | numpy, the standard array library. Used for the memory, random actions, and handing results back to the SUMO code. |
| 5 | `import torch` | PyTorch, the neural-network library. |
| 6 | `import torch.nn.functional as F` | Ready-made functions that have no weights. Only `F.mse_loss` is used. |
| 8 | `from ..common.nets import mlp, soft_update` | Two helpers from [nets.py](../hrl/common/nets.py). `..` means "go up one folder" (from `hrl/lower` to `hrl`), then into `common`. |
| 9 | `from ..common.replay import ReplayBuffer` | The memory, from [replay.py](../hrl/common/replay.py). |

### Helper 1: `mlp` builds a network
```python
def mlp(n_in, n_out, hidden):
    return nn.Sequential(nn.Linear(n_in, hidden), nn.ReLU(), nn.Linear(hidden, hidden), nn.ReLU(),
                         nn.Linear(hidden, n_out))
```
- **`nn.Linear(n_in, n_out)`**: each output is a weighted sum of all the inputs plus a constant (the
  **bias**). The weights and biases are the numbers that get learned. For example, `Linear(19, 256)`
  has 19×256 + 256 = 5,120 of them.
- **`nn.ReLU()`**: replaces negative numbers with 0, i.e. `max(0, x)`. Without it, stacking Linear
  layers collapses into one big Linear layer, which can only represent straight-line relationships.
  ReLU lets the network represent bends and curves.
- **`nn.Sequential(...)`**: chains the layers, so each one's output feeds the next.
- The result is input → 256 → 256 → output. This is the standard plain network, called an **MLP**
  (multi-layer perceptron).

### Helper 2: `soft_update` makes a target slowly follow its critic
```python
def soft_update(target, source, tau):
    with torch.no_grad():
        for t, s in zip(target.parameters(), source.parameters()):
            t.mul_(1 - tau).add_(tau * s)
```
- **`.parameters()`**: all the weight tensors of a network.
- **`zip(...)`**: pairs each target weight with the matching critic weight.
- **`t.mul_(1 - tau).add_(tau * s)`**: computes t = 0.995·t + 0.005·s, so the target moves 0.5% toward
  the critic. A trailing `_` means "change the tensor in place" instead of making a new one.
- **`torch.no_grad()`**: this is copying, not learning, so PyTorch doesn't need to track gradients.
- The effect is that the targets trail the critics by roughly 1/0.005 = 200 updates.

### Helper 3: `ReplayBuffer`, the memory
- **`__init__`**: creates empty numpy arrays big enough for `capacity` = 1,000,000 experiences of each
  field.
  - `size` is how many are filled.
  - `ptr` is where the next one goes.
- **`add_batch(**items)`**: `**items` collects the named arguments (`s=..., a=..., ...`) into a dict.
  - For each row, it writes every field at position `ptr`, then moves `ptr` forward.
  - `% capacity` wraps `ptr` back to 0 when the end is reached, so once the memory is full the
    **oldest** experiences are overwritten. This is called a **ring buffer**.
- **`sample(batch)`**: `np.random.randint(0, size, size=batch)` picks `batch` random row numbers, and
  the same row can come up twice. It returns those rows as torch tensors.
- **`state_dict`**: never used. Memories aren't saved in checkpoints.

---

## The class

### `__init__` (lines 12–28): building everything

- **Line 12, `class LowerSAC:`**: a **class** bundles data and functions together. Inside it, `self`
  means "this particular object".
- **Line 13, `def __init__(self, obs_dim, cfg):`**: `__init__` runs once, when the object is created.
  That happens in `build_agents` in runner.py.
  - `obs_dim` = 19: the 19 numbers describing one CAV's situation, built in
    [state.py](../hrl/lower/state.py). (That is with a Concurrent signal set-up, 8 phases. With
    Exclusive there are 9 phases, so 20 numbers; this walkthrough uses 19 throughout.)
    - distance to the stop line, speed, gap to the leader, the leader's speed and acceleration;
    - the current phase (8 numbers, one of them 1);
    - time left in the window, whether its lane is green now, goal information (`u_goal`, `ds_ref`);
    - EV or ICE, and whether it's green in the selected phase.
  - `cfg` is the configuration from [hac_config.py](../hac_config.py).
- **Line 14**: keep the config for later.
- **Line 15**: `h = 256`, the width of the hidden layers.
- **Line 16, `self.actor = mlp(obs_dim, 2, h)`**: the actor network, 19 → 256 → 256 → **2**. The two
  outputs are:
  - **mu**: the centre of the actor's preferred action;
  - **log_std**: how spread out, or unsure, it is.

  This isn't the acceleration yet. That comes after the squashing step in `_sample`.
- **Line 17**: the two critics, each 20 → 256 → 256 → 1. The input is the 19 situation numbers plus 1
  action, and the output is one Q-value.
- **Line 18**: the two target critics, with the same shape.
- **Lines 19–20**: `state_dict()` returns a network's weights, and `load_state_dict(...)` copies weights
  in. So q1_t starts as an exact copy of q1, and q2_t of q2.
  - This makes each **target** a copy of its own critic.
  - q1 and q2 themselves start different, with random weights. That's useful: it gives two
    independent opinions.
- **Line 21, `self.log_alpha = torch.zeros(1, requires_grad=True)`**:
  - A tensor holding [0.0].
  - `requires_grad=True` tells PyTorch "this number is learned, compute gradients for it".
  - α = e⁰ = 1 at the start.
  - **Why store log α instead of α?** α must stay positive, and e to any power is positive. So the
    optimizer can move `log_alpha` freely and α can never go negative.
- **Lines 22–24**: three Adam optimizers, each owning one set of weights:
  - the actor's weights;
  - both critics' weights, joined into one list with `+`;
  - `log_alpha`.

  Each optimizer only ever changes its own weights. The target critics have **no** optimizer; they
  only move through `soft_update`.
- **Line 25**: sets the action range (next section).
- **Lines 26–28**: the memory. Each field gets a shape and a number type:
  - `"s"`: 19 numbers;
  - `"a"`: 1 number;
  - `"r"`: a single number (shape `()`);
  - `"s2"`: 19 numbers;
  - `"done"`: a single number, 1.0 or 0.0.

  `np.float32` is a 32-bit decimal number, the standard type for neural networks.

### `_set_action_range` (lines 30–47): how y becomes an acceleration

A leading `_` in a name means "internal helper, not for outside use". That's only a convention.

The actor's squashed output y lies between −1 and +1. This function sets three numbers: `a_center`,
`a_neg` (the stretch on the braking side) and `a_pos` (the stretch on the accelerating side). Then the
acceleration is `a_center + stretch × y`.

| Mode | a_center | a_neg | a_pos | Range |
|---|---|---|---|---|
| `asymmetric` (default) | 0 | 4.5 (= −a_min) | 3 | [−4.5, 3], and y = 0 gives 0 |
| `full` | −0.75 | 3.75 | 3.75 | [−4.5, 3], and y = 0 gives −0.75 |
| `symmetric` (Sec. 3.4) | 0 | 3 | 3 | [−3, 3] |

- **Line 45, `raise ValueError(...)`**: stops the program with a message if the name is misspelled.
  - `f"...{name!r}"` is an **f-string**, which inserts the value of `name` into the text.
  - `!r` prints it with quotes, so a typo is easy to spot.
- **Line 46**: remember the name. It is saved in checkpoints.
- **Line 47**: write it into the config too, so the saved `config.json` matches the actor actually
  used.

### `_scale` (lines 49–53): the stretch for each y
- It returns 4.5 where y < 0 and 3 where y ≥ 0.
- **`isinstance(y, torch.Tensor)`** asks whether y is a torch tensor rather than a numpy array.
  `random_action` uses numpy; everything else uses torch.
- **`torch.where(cond, A, B)`** works element by element: it takes A where `cond` is true and B
  elsewhere.
- **`torch.full_like(y, 4.5)`** makes a tensor with y's shape, filled with 4.5.
- **`np.where`** is the same as `torch.where`, for numpy.
- The docstring's "da_raw/dy" means "how much the acceleration changes per unit of y", which is
  exactly the stretch. It's needed again in `_sample`.

### `_to_accel` (lines 55–56)
- Converts y to an acceleration. For example, y = −0.5 gives 0 + 4.5 × (−0.5) = −2.25 m/s².

### `alpha` (lines 58–60)
- **`@property`** is a **decorator**: a tag that changes how the function below it behaves. It lets
  you write `self.alpha` without parentheses, even though the value is recomputed each time.
- **`.exp()`** computes e^log_alpha. The result stays linked to `log_alpha`, so gradients can flow
  back to it.

### `_dist` (lines 62–64): what the actor wants and how sure it is
- `s` is a batch of situations, of shape (N, 19).
- **`self.actor(s)`** runs the network and gives (N, 2).
- **`.chunk(2, -1)`** cuts that into 2 pieces along the last dimension (`-1` means "last"). That gives
  `mu` (N, 1) and `log_std` (N, 1).
- **`torch.clamp(log_std, -5, 2)`** limits log_std to [−5, 2], so std = e^log_std stays between 0.0067
  and 7.4. This stops std from collapsing to 0 (the log of 0 is −∞, which breaks the maths) or from
  exploding.
- The actor is describing a **bell curve** (normal distribution): centred at `mu`, with width `std`.

### `_sample` (lines 66–72): pick a random action, and say how likely that pick was

This is the most important small function in the file.

- **Line 67**: get the centre and the width.
- **Line 68, `u = mu + std * torch.randn_like(mu)`**:
  - `torch.randn_like(mu)` gives random numbers from the standard bell curve (centre 0, width 1), in
    the same shape as `mu`.
  - Multiplying by `std` and adding `mu` turns that into a draw from the actor's own bell curve.
  - Writing it this way is the **reparameterization trick**. PyTorch can then trace how u depends on
    mu and std, so the actor can be trained through the sampled action. This is used in Part 2 of
    `update`.
- **Line 69, `y = torch.tanh(u)`**: tanh squashes any number into (−1, 1). For example, tanh(0) = 0,
  tanh(1) = 0.76, tanh(3) = 0.995.
- **Line 70**: the log-probability of u under the bell curve. It's the normal-distribution formula in
  log form: −½((u−mu)/std)² − log(std) − ½·log(2π).
  - **`.sum(-1)`** adds up over the action dimension (there's only one, the acceleration) and removes
    it, so (N, 1) becomes (N,).
- **Line 71**: a correction for converting u into an acceleration.
  - Stretching changes probabilities. If a region is stretched 3×, the probability per m/s² there
    becomes 3× smaller.
  - The total stretch from u to the acceleration is `scale × (1 − y²)`, because the slope of tanh is
    1 − tanh².
  - So the code subtracts the log of that stretch.
  - **`+ 1e-6`** is a tiny safety margin so we never take log(0) when y rounds to exactly ±1.
- **Line 72**: returns the acceleration and its log-probability `logp`.

**Worked example.** Take mu = 0, std = 1, and a random draw of 0.5:
- u = 0.5, y = tanh(0.5) = 0.462, so the acceleration is 3 × 0.462 = **+1.39 m/s²**.
- Line 70 gives −0.125 − 0 − 0.919 = −1.044.
- Line 71 subtracts log(3 × (1 − 0.462²)) = log(2.36) = 0.858.
- So **logp = −1.90**.

**Why logp matters.** −logp measures how surprising a pick was. A narrow bell curve makes picks
likely, so logp is high. A wide one makes them unlikely, so logp is very negative. Averaged over many
picks, −logp is the **entropy**: how random the actor is. SAC uses it as the randomness bonus.

### `act` (lines 74–84): the actual commands, every 0.5 s
- **`@torch.no_grad()`**: a decorator meaning "inside this function, don't track gradients". We're
  only using the network here, not training it, so this is faster and uses less memory.
- `obs` has shape (N, 19), one row per CAV in the zone.
- **Lines 76–77**: if there are no CAVs, return an empty array (`np.zeros(0)`) instead of running the
  network on nothing.
- **Line 78**: `np.asarray(..., dtype=np.float32)` converts to a numpy float32 array, and
  `torch.as_tensor(...)` turns that into a torch tensor without copying.
- **Lines 79–81, deterministic**: no randomness. It takes `mu`, the centre of the bell curve, then
  applies tanh and converts to an acceleration. This is used in **evaluation**: hac_loop passes
  `deterministic=not self.training`.
- **Lines 82–83, training**: a random draw through `_sample`, so the actor explores. In `a, _ = ...`,
  the `_` throws away `logp`, which isn't needed here.
- **Line 84**: `a` has shape (N, 1).
  - `.squeeze(-1)` removes the size-1 dimension, giving (N,).
  - `.numpy()` converts to numpy.
  - `.astype(float)` converts to ordinary 64-bit numbers for the CBF and SUMO code.

### `random_action` (lines 86–87)
- **`np.random.uniform(-1, 1, size=n)`** gives n random numbers, with every value between −1 and 1
  equally likely. These are then converted to accelerations.
- It's used for the first 5000 experiences ([hac_loop.py:223](../hrl/hac_loop.py#L223)). An untrained
  actor's choices are meaningless, so the memory is first filled with varied actions.

---

### `update` (lines 89–117): one learning step

This runs once per simulation step during training, once the memory holds at least 5000 experiences.

**Setup (lines 90–92)**
- **Line 90**: picks 256 random past experiences. `b` is a dict of tensors.
- **Line 91**: unpacks them:
  - `s` (256, 19): the situation;
  - `a` (256, 1): the action the actor asked for (before the CBF);
  - `r` (256,): the reward it got;
  - `s2` (256, 19): the situation 0.5 s later;
  - `d` (256,): 1 if that CAV's episode ended (it left the zone), 0 otherwise.
- **Line 92**: `gamma = 0.975`, the **discount**: future rewards count less. A reward 1 step (0.5 s)
  later is worth ×0.975, 10 steps (5 s) later ×0.78, and 40 steps (20 s) later ×0.36.

**Part 1: train the critics (lines 93–101).** The goal is that Q(s, a) should equal "reward now + the
discounted value of what follows".
- **Line 93, `with torch.no_grad():`**: the "correct answer" is fixed. We don't train through it.
- **Line 94**: what would the actor do in the next situation `s2`? That gives `a2` and its `logp2`.
- **Line 95**: ask both **target** critics about (s2, a2).
  - **`torch.cat([s2, a2], -1)`** glues 19 + 1 columns into 20.
  - **`torch.min(...)`** takes the smaller of the two answers, row by row (the pessimistic choice).
  - `.squeeze(-1)` turns (256, 1) into (256,).
- **Line 96, `y = r + gamma * (1 - d) * (q_t - self.alpha * logp2)`**:
  - `r` is the reward of this step.
  - `q_t − α·logp2` is the value of the next situation plus a randomness bonus. −α·logp2 is
    positive, and bigger when the next action is more random.
  - **`(1 - d)`**: if the CAV left the zone, d = 1, so nothing follows and the answer is just `r`.
  - ⚠️ This `y` is a **new** variable, the correct answer. It has nothing to do with the tanh `y` in
    `_sample`; the same letter is reused for a different thing.
- **Line 97**: glues together the situation and the action actually taken.
- **Line 98**: **`F.mse_loss(prediction, answer)`** is the average of (prediction − answer)² over the
  256 rows (mean squared error). q1's error and q2's error are added together.
  - Each critic's weights appear only in its own term, so each learns only from its own error.
  - Adding the two just lets one ritual train both.
- **Lines 99–101**: the ritual with `opt_q`, which nudges q1 and q2.

**Part 2: train the actor (lines 103–109).** The goal is to pick actions the critics rate highly,
while staying somewhat random. ("pi", π, is the standard symbol for a policy.)
- **Line 103**: fresh actions for the same situations `s`. This time it's outside `no_grad`, so
  gradients can flow.
- **Lines 104–105**: the critics score those new actions, again taking the pessimistic minimum.
- **Line 106, `pi_loss = (self.alpha.detach() * logp - q_new).mean()`**: making this small means
  making `q_new` big (good actions) and `logp` small (more random), with α setting the balance between
  the two.
  - **`.detach()`** means "use α's value, but treat it as a fixed number here". The actor must not
    change α.
- **Lines 107–109**: the ritual with `opt_actor`.
  - The gradients travel from the loss, through the critics, into the action `a_new`, then into mu and
    std, and finally into the actor's weights. That path only exists thanks to the reparameterization
    trick on line 68.
  - Only the actor's weights change, because `opt_actor` owns only those.
  - The backward pass also leaves gradients on the critics' weights. They're erased by
    `opt_q.zero_grad()` at the next update, so they do nothing.

**Part 3: tune α (lines 111–114).**
- `alpha_loss = −mean(log_alpha × (logp + target))`, with target = −1.
- Call the current randomness H = mean(−logp). The loss then simplifies to
  **log_alpha × (H − target)**.
  - **H > −1** (more random than wanted): lowering log_alpha lowers the loss, so **α shrinks**.
  - **H < −1** (too certain): **α grows**.
- **`logp.detach()`**: training α must not change the actor.
- The ritual with `opt_alpha` nudges only `log_alpha`.
- So α **is** learned, but toward a fixed randomness target, not toward more reward.

**Part 4: the targets follow (lines 115–116).** Each target moves 0.5% toward its critic.

**Line 117**: returns numbers for logging.
- **`.item()`** turns a one-number tensor into a plain Python number; `float(...)` does the same for α.
- These end up in `train_log.csv` as `lower_q_loss` and `lower_alpha`.

---

### `state_dict` (lines 119–121): pack everything for a checkpoint
- **`{k: ... for k in (...)}`** is a **dict comprehension**: it builds a dict in one line.
- **`getattr(self, "actor")`** is the same as `self.actor`; it gets an attribute from its name written
  as text.
- A network's **`.state_dict()`** is its weights.
- **`|`** merges two dicts (Python 3.9 or later).
- **`log_alpha.detach().clone()`** makes a separate copy, with no link to gradients.
- `"action_range"` is stored so the checkpoint remembers its range.
- **Not saved**: the optimizers' internal memory and the replay buffer. That's why a resumed run starts
  with an empty memory.

### `load_state_dict` (lines 123–132): the reverse
- **Lines 124–125**: load the weights of all five networks.
- **Lines 126–127, `self.log_alpha.copy_(...)`**: copies the values **into** the existing tensor, in
  place.
  - Why not just `self.log_alpha = sd["log_alpha"]`? Because `opt_alpha` holds a reference to the
    original tensor. Replacing it would leave the optimizer nudging an orphaned tensor, and α would
    quietly stop learning.
  - `no_grad` is needed because otherwise PyTorch refuses to change, in place, a tensor that requires
    gradients.
- **Line 129, `sd.get("action_range", ...)`**: reads the value if it exists, otherwise keeps the
  current one. For old checkpoints, runner.py fills it in from their saved config.
- **Lines 130–132**: if the checkpoint's range differs from the config's, switch to the checkpoint's
  range and print a note.

---

## The whole thing in one picture

```
every 0.5 s (hac_loop):
  each CAV's 19 numbers ──► act() ──► a_raw ──► CBF ──► SUMO
  0.5 s later: reward r ──► (s, a_raw, r, s2, done) into the memory

  then update():
     256 random memories
       ├─ Part 1: critics learn  Q(s,a) ≈ r + 0.975·(1−done)·(pessimistic Q of next + α·randomness)
       ├─ Part 2: actor learns   to pick high-Q actions + α·randomness
       ├─ Part 3: α adjusts      so randomness stays at the target (−1)
       └─ Part 4: targets creep 0.5% toward the critics
```

---

## Follow-up questions

### Why does the memory store a_raw when the reward comes from the action after the CBF?

The reward does reflect what really happened: the energy term uses the **measured** acceleration
(`a_meas`, [hac_loop.py:115](../hrl/hac_loop.py#L115)), the result after the CBF and SUMO.

The memory stores a_raw because **the memory exists to train the actor, and the actor only controls
a_raw**. From the actor's point of view, the CBF is part of the world: "I ask for a_raw → the world
(CBF + SUMO) does something → I get a reward and a new situation."

1. **The actor's training asks about requests.** Part 2 of `update` asks the critic "how good is the
   actor's output a_new here?", and a_new is a request. So the critic has to learn Q(s, a_raw). If the
   memory stored a*, the critic would only ever see actions the CBF allowed and would have to guess
   about unsafe requests.
2. **Part of the reward depends on a_raw.** The intervention penalty is `w_s · dt · max(0, a_raw − a*)`.
   With a* in the memory, nothing in (situation, action) would explain that penalty.
3. **It's still consistent.** The CBF is a fixed rule, and its inputs are among the actor's 19 numbers.
   So "request a_raw in situation s" has a well-defined outcome.

Example: the CBF allows at most a* = −2 here (w_s = 1, dt = 0.5).

| Actor requests | Applied | Penalty |
|---|---|---|
| −2.5 | −2.5 | 0 |
| −2 | −2 | 0 |
| 0 | −2 (CBF) | 1.0 |
| +3 | −2 (CBF) | 2.5 |

Requests of 0 and +3 produce the same motion but different penalties, so the critic learns that the
value drops above −2 and the actor learns to brake by itself. Without the penalty, every request above
−2 would have the same value, and the actor would get no signal to respect the limit.

### What does "done" mean?

`done` is the standard RL name for "the episode is over". Each CAV has its own lower episode, from
entering the 200 m control zone to 30 m past the stop line. `done = 1` means the CAV is gone after this
step: it left the zone ([hac_loop.py:109](../hrl/hac_loop.py#L109)) or vanished, for example
teleported ([hac_loop.py:114](../hrl/hac_loop.py#L114)).

- In `update` line 96, `(1 − done)` = 0, so the correct answer is just the last reward: no more rewards
  follow for that CAV.
- The stored next situation is a placeholder (the CAV's own situation) and gets multiplied by 0.
- It's stored as 1.0/0.0 so it can be multiplied.

Not marked done:
- the end of a window or option (the CAV keeps driving);
- the simulation ending while a CAV is still in the zone. Those experiences are **thrown away**
  ([hac_loop.py:272-275](../hrl/hac_loop.py#L272-L275)), because the car would have kept collecting
  rewards. That is a **truncation** (stopped from outside), not a **termination** (genuinely over).

### Isn't −log p always positive? Why compare it with −1?

For a continuous action, p is a probability **density** (the height of the bell curve), not a
probability. Only the area under the curve has to be 1, and area ≈ height × width, so a narrow curve
is tall and its density can exceed 1. Then log p > 0 and −log p < 0.

| Actor's spread σ of the acceleration | Average −log p ≈ log σ + 1.42 | What α does |
|---|---|---|
| 1 m/s² (early training) | +1.42 | shrinks |
| 0.3 m/s² | +0.22 | shrinks |
| **0.09 m/s²** | **−1** (target) | stays |
| 0.05 m/s² | −1.58 | grows, pushing the actor to widen |

So the target −1 means "keep the randomness around ±0.09 m/s², no narrower". These values are
approximate and hold while the actor isn't pressing against the −4.5 or +3 limits.

- The upper level picks among phases, so its p is a true probability and −log p ≥ 0. Its target is
  positive: 0.5 × log(number of legal phases).
- Densities depend on units, so "−1" isn't universal. The common SAC recipe (−1 per action dimension)
  assumes actions on a −1 to +1 scale; on our m/s² scale it asks for about ±0.09 m/s² instead of
  about ±0.3.

### The actor loss as an equation

```
L_actor(φ) = (1/B) · Σᵢ [ α · log π_φ(ãᵢ | sᵢ)  −  min( Q₁(sᵢ, ãᵢ), Q₂(sᵢ, ãᵢ) ) ]
```

with the sampled action (reparameterization trick):

```
εᵢ ~ N(0, 1)
uᵢ = μ_φ(sᵢ) + σ_φ(sᵢ) · εᵢ
yᵢ = tanh(uᵢ)
ãᵢ = k(yᵢ) · yᵢ,      k(y) = 4.5 if y < 0,  3 if y ≥ 0
```

and its log-probability:

```
log π_φ(ãᵢ | sᵢ) = −½ ((uᵢ − μ)/σ)² − log σ − ½ log(2π)  −  log( k(yᵢ) · (1 − yᵢ²) )
```

| Symbol | Meaning | In the code |
|---|---|---|
| φ | the actor's weights, the only thing this loss changes | `self.actor`, `opt_actor` |
| B | batch size, 256 | `.mean()` |
| sᵢ | a situation from the memory | `s` |
| ãᵢ | a fresh action sampled now (not the one in the memory) | `a_new` |
| α | the randomness weight, held fixed here | `self.alpha.detach()` |
| min(Q₁, Q₂) | pessimistic critic score | `q_new` |

Minimising it means maximising `min(Q₁, Q₂) + α · (−log π)`: pick good actions, and stay random,
weighted by α.

### How are the target networks updated?

Every time `update()` runs, which during training is once per simulation step (every 0.5 s) once the
memory holds 5000 experiences. Not during the random warm-up and not in evaluation. They have no loss
and no optimizer. At the end of each update, every weight (about 71,000 per critic) does:

```
target_weight ← 0.995 · target_weight + 0.005 · critic_weight
```

If a critic weight jumps from 1.0 to 2.0 and stays there, the target reaches 1.005 after 1 update,
1.50 after 138 (about 70 s of simulation), 1.63 after 200 and 1.95 after 600. So the targets are a
smoothed copy about 100 s behind the critics.

Why: the critics are trained toward `r + γ·(1−done)·(Q_target − α·log p)`. If that Q came from the
critic being trained, each update would also move its own answer, and training can spiral out of
control. A slowly moving target keeps the answer steady.

### Is there an MPC warm-up for the lower level?

No. The MPC warm start is for the **upper level only** (the "MPC warm start, upper level only" block
in [hac_config.py](../hac_config.py)).

| | Upper level (phases) | Lower level (accelerations) |
|---|---|---|
| With `--init-upper` | Actor cloned from the MPC, critic pre-trained, ~1,200 MPC transitions in its memory, no random-phase episodes, actor frozen for 3 episodes | Random actions until 5,000 experiences, then its own actor |
| Without | Random legal phases for 5 episodes; learning starts after 500 transitions | Same |

With roughly 20–30 CAVs in the zone, 5,000 experiences take about the first minute or two of
episode 0 (a rough estimate; `lower_buffer` in train_log.csv shows the real numbers). The random
actions still pass through the CBF and SUMO's checks, so they stay safe.

The lower level doesn't copy the MPC because its CAVs don't match this agent well: the MPC sends speed
commands, not accelerations, and its CAVs had no s_ref goals and no CBF.

The lower memory is not saved in checkpoints, so every `--resume` repeats the 5,000 random actions.
