# Lecture 11 Notes

**Lecture 11:** https://docs.google.com/presentation/d/1Q6z5NeoF2kP3zAuVbUPGw7dr8uE4zxZchvR-DGBkW8s/edit?usp=sharing

1. Motion-planning architecture and the local-planning problem
2. Configuration space and the formal motion-planning problem
3. Sampling-based planning: PRM, MOP, and RRT
4. RRT design for a race car
5. Paths, splines, continuity, and curvature
6. Clothoids and dynamically feasible trajectories
7. Sampling clothoids and state-lattice planning
8. Advanced graph-based local planning

## 1. Motion-planning architecture and the local-planning problem

### Continuous motion planning

- **Goal:** Plan collision-free trajectories through cluttered space.
- In **discrete motion planning**, vehicle motion is represented by a set of discrete actions.
- In **continuous motion planning**, the actions are based on the vehicle's actual dynamics. The environment is not fully discretized, so the dimensionality of the planning problem becomes a more significant challenge.
- We will focuse on local planning for **non-holonomic robots**, particularly Ackermann-steered vehicles.

### Where the local planner fits

A planning and control stack separates decisions by scope:

- **Mission/global planner — “What is the overall goal of the vehicle?”**
  - Finds a globally optimal path to the final goal.
  - Depending on the objective, optimality might mean shortest distance, minimum time, or minimum energy.
- **Behavioral planner — “What rules should the vehicle follow in different situations?”**
  - Selects the currently best plan from multiple viable plans.
  - Uses defined cost functions to compare candidate plans.
- **Local planner — “What are viable trajectories from the current position to goals?”**
  - Finds trajectories the vehicle can dynamically follow over a finite planning horizon.
- **Controller**
  - Tracks the selected trajectory. Pure Pursuit was covered previously as a path-tracking method.

- **Example**
  1. Global planner: Your desired route goes straight along the raceline.
  2. Behavioral planner: Decides to overtake on the left.
  3. Local planner: Generates possible trajectories around the opponent and finds a collision-free one.
  4. Pure Pursuit: Tracks that selected trajectory.
  5. Repeat as new sensor data arrives.

The local planner therefore needs to answer three practical questions:

- How do we distinguish **free space** from **occupied space**?
- How do we generate a trajectory that spans free space?
- How do we generate trajectories efficiently enough for online planning?

### Navigation-planning approaches

Motion planning as two broad families:

- **Search-based planning**
  - Includes grid planning, A*, and A* lattice planning.
- **Sample-based planning**
  - Includes Rapidly-exploring Random Trees (RRT).

Graph-based methods such as Dijkstra's algorithm and A* are useful background, but the emphasis here is on continuous planning and sampling-based methods.

## 2. Configuration space and the formal motion-planning problem

### Workspace versus configuration space

- A robot is **not a point**. Its geometry and orientation affect whether it collides with an obstacle.
- A **configuration** is a complete specification of the position of every point in the system.
- The **configuration space (C-space)** is the set of all possible configurations or transformations of the robot.
- The **workspace** describes the robot's coordinates in the same coordinate system as the world it is operating in.

C-space is a useful abstraction because it lets us apply the same motion-planning algorithms to problems with different robot geometries and kinematics.

For a race car:

- Workspace pose can be represented by `(x, y, z, θ)`.
- The full C-space depends on what is included in the state. It may include `(x, y, z, heading, linear velocity, angular velocity, motor RPM, …)`.
- Additional constraints can restrict which configurations are attainable. Even in an obstacle-free workspace, not every workspace coordinate necessarily corresponds to an attainable vehicle state.

### The motion-planning problem

Given:

- A robot configuration space, `C`.
- The set of obstacle configurations, `C_obs`.
- An initial configuration, `q_init`.
- A goal configuration, `q_goal`.
- Optionally, a cost function.

Find a continuous path `x`:

$$
x:[0,1]\rightarrow C
$$

such that:

- It starts at the initial configuration: `x(0) = q_init`.
- It reaches the goal configuration: `x(1) = q_goal`.
- It avoids obstacles for the entire path:

$$
x(s)\notin C_{\mathrm{obs}}\quad \forall s\in[0,1]
$$

- Optionally, it minimizes the specified path cost.

### Completeness and optimality

- An algorithm is **complete** if it:
  - Terminates in finite time.
  - Returns a solution when one exists.
  - Returns failure when no solution exists.
- An algorithm is **optimal** if it returns the minimum-cost solution whenever a solution exists.
- Complete motion-planning algorithms exist, but their runtime increases exponentially with the number of degrees of freedom of the robot.
- This makes many complete algorithms impractical. Practical algorithms relax completeness guarantees in some way.

### Motion-planning representations

The central task in a motion-planning algorithm is to convert the formal problem into a representation that can be searched.

- Search is usually the final step of motion planning.
- Common representations include **trees, grids, and graphs**.

### Discrete versus continuous planning

- **Discrete motion planning**
  - Uses a discrete representation of the world, often a graph.
  - Nodes can represent points of interest and edges can represent roads or available transitions.
  - Search algorithms such as BFS, DFS, Dijkstra's algorithm, and A* traverse the representation.


![Discrete motion-planning representation](/assets/module-c/lecture-11/discrete-motion-planning.png)
- **Continuous motion planning**
  - Plans collision-free trajectories through cluttered space.
  - Uses actual vehicle dynamics as actions rather than only abstract discrete moves.
  - Avoids fully discretizing the environment, but faces a more difficult dimensionality problem.

![Continouous motion-planning representation](/assets/module-c/lecture-11/cont-motion-planning.png)

## 3. Sampling-based planning: PRM, MOP, and RRT

### Probabilistic Roadmaps (PRM)

PRM separates planning into a roadmap construction phase and a query phase.

**Build phase**

- Randomly sample points in configuration space.
- Connect sampled points subject to two limits:
  - A connection must be within a distance ball `D`.
  - Each point has at most `K` connections.
- Add a connection only if it is obstacle-free.

**Query phase**

- Add start and goal nodes to the roadmap.
- Run a graph-search algorithm such as A*, Dijkstra, or D* to find a route.

![PRM roadmap construction in configuration space](/assets/module-c/lecture-11/cont-motion-planning.png)

### Moving Object Planning (MOP)

MOP is similar to PRM, but it does not pre-compute the roadmap.

- It incrementally constructs the roadmap by extending it from existing nodes.
- The roadmap is a **directed tree** rooted at the initial state and initial time point.
- The tree is oriented along the time axis.

**MOP versus lattice planning**

- **Lattice planning:** applies a fixed, pre-generated set of moves at each node.
- **MOP:** generates moves online and applies them at each node.

**MOP limitation**

- MOP tends to extend the graph near regions where the graph already exists.
- This can leave other parts of the space insufficiently explored.
- The sampling strategy therefore needs to reduce sampling in regions that are already dense.

![MOP roadmap growing from the initial state over time]( /assets/module-c/lecture-11/mop-roadmap.png)

### Rapidly-Exploring Random Trees (RRT)

RRT is similar to MOP because it incrementally builds a tree, but it uses a different exploration strategy.

- It builds a rapidly exploring random tree in state space, starting at `s_start`.
- It integrates control inputs so that the vehicle's **kinodynamic constraints** are satisfied.
- It stops when the tree gets sufficiently close to `s_goal`.
- The approach can be extended into more advanced planning techniques.

![RRT: How]( /assets/module-c/lecture-11/rrt-how.png)

#### Basic RRT expansion

To extend an RRT:

1. Pick a random point `a` in the state space `X`.
2. Find `b`, the existing tree node closest to `a`.
3. Find control inputs `u` that steer the robot from `b` toward `a`.
4. Apply `u` for a duration `δ`, causing the robot to reach a new state `c`.
5. If the motion from `b` to `c` is collision-free, add `c` to the tree and store `u` with the new edge.

The sampled point `a` is a target for exploration; the vehicle does not necessarily reach it. The steering/control process determines the reachable new node `c`.

![RRT expansion: sample, nearest node, steering input, and new node]( /assets/module-c/lecture-11/rrt-expansion.png)

#### Executing the path

Once the RRT reaches the goal region:

- Backtrack through the tree to identify the edges connecting `s_start` to `s_goal`.
- Drive the robot using the control inputs stored along those edges.

#### Basic RRT properties

- Rapidly explores open space.
- Explores all directions evenly under uniform sampling.
- Can be inefficient at exploring promising directions, including directions toward the goal.

#### Goal-biased RRT

- With a small fraction of samples (for example, **0.05**, the *goal bias*), choose the goal itself as the state to explore toward.
- This makes exploration progress toward the goal more quickly.
- Tuning guidance:
  - More open space → use a larger goal bias.
  - More obstacles or maze-like paths → use a smaller goal bias.

![Uniform RRT]( /assets/module-c/lecture-11/goal-biased-rrt.png)

#### Bidirectional RRT

- Grow two trees and bias each tree toward nodes in the other tree.
- The two-sided exploration can help connect the start and goal regions.

![Bidirectional RRT growing from start and goal]( /assets/module-c/lecture-11/bidirectional-rrt.png)

#### RRT pseudocode

The core algorithm maintains a vertex set `V` and edge set `E`:

```text
function rrt(xinit, max_iter):
    V ← {xinit}                 // vertices
    E ← ∅                       // edges

    for i = 1:max_iter:
        xrand ← SampleFree()    // collision-free random configuration
        xnearest ← Nearest(G=(V,E), xrand)
        xnew ← Steer(xnearest, xrand)

        if ObstacleFree(xnearest, xnew):
            V ← V ∪ {xnew}
            E ← E ∪ {(xnearest, xnew)}

    return G=(V,E)
```

- `SampleFree()` chooses a random collision-free configuration.
- `Nearest()` finds the closest existing tree node.
- `Steer()` determines how to extend from that node toward the sample.
- `ObstacleFree()` checks the entire proposed connection before it is accepted.

#### Sampling strategy: uniform versus biased

- **Uniform sampling** spreads exploration across the space.
- **Biased sampling** directs some samples toward selected regions or targets.
- Goal bias is one example of biased sampling.
- The sampling strategy affects how quickly the tree explores useful parts of the space; a strong bias is not always beneficial in cluttered or maze-like environments.

#### Completeness and optimality of RRT

- **Probabilistically complete:** if a solution exists, the probability that RRT finds one approaches 1 as the number of samples increases.
- **Not optimal:** random sampling does not guarantee that the returned path has minimum cost.
- RRT variants exist that take solution cost into account.

### Differences between PRM, MOP, and RRT

| Method | How it builds the graph |
|---|---|
| **PRM (Probabilistic Roadmap)** | Randomly samples many configurations, then connects nearby collision-free nodes to create a roadmap. The start and goal are added later, and a graph-search algorithm finds a path. |
| **MOP (Moving Object Planning)** | Incrementally grows a directed tree from the initial state. It generates possible moves online rather than using a fixed set of pre-generated moves. |
| **RRT (Rapidly-exploring Random Tree)** | Incrementally grows a tree by repeatedly sampling a random target, finding the nearest existing node, and steering toward the target using control inputs. If the resulting motion is collision-free, a new node is added. |

**Key differences:**
- **PRM:** Builds a roadmap first, then searches it for a path.
- **MOP:** Grows a tree incrementally, generating moves as it expands.
- **RRT:** Grows a tree incrementally using random target samples to guide exploration.

## 4. RRT design for a race car

### Challenges for race-car motion planning

- **Dimensionality:** including more information in the robot state increases the dimensionality of the planning space.
- **Responsiveness:** the planner must react quickly when the car is travelling at high speed.
- **Obstacles:** obstacles may be dynamic and moving, as in head-to-head racing.
- **Motion constraints:** the vehicle is subject to kinematic or dynamic constraints.

### Using RRT as a local planner

A local RRT planning loop can be organized as follows:

1. Create a local occupancy grid from sensor scans.
2. Choose a local goal from the reference path, in a manner similar to choosing a lookahead target in Pure Pursuit.
3. Expand an RRT to find a path through free space.
4. Track the current path with a path tracker.
5. Update the scan information, choose a new local goal, and repeat.

This is a **receding-horizon** approach: repeatedly plan over a local horizon, track the current plan, then re-plan as new information arrives.

### Steering and collision checking

- A system-specific **steering function** is needed. It must respect the vehicle's constraints when generating a connection between two states.
- A system-specific **collision-checking function** is also needed.
- The edge between two RRT nodes should represent the trajectory generated by the steering function, not merely a straight line between the node positions.
- This representation makes it possible to check the actual trajectory for collisions and to ensure that the edge is dynamically feasible.

![RRT steering trajectory between an existing node and a new sample]( /assets/module-c/lecture-11/rrt-steering-trajectory.png)
<!-- slide 65 -->

![Collision checking along a generated RRT trajectory]( /assets/module-c/lecture-11/rrt-trajectory-collision-checking.png)
<!-- slide 67 -->

## 5. Paths, splines, continuity, and curvature

### Representing a path

- In Pure Pursuit, vehicle behavior is defined in relation to waypoints or a path.
- A waypoint logger and a smoothing function have been used to create paths.
- A spline provides a more structured way to represent the path:
  - Change the spline parameters to change the path shape.
  - Sample discrete points from the spline to obtain `(x, y)` tuples.

### Splines as piecewise polynomials

- A **spline** is a piecewise polynomial.
- The curve is divided into consecutive segments.
- Each segment is a low-degree polynomial that interpolates the control points.
- The segments need continuity constraints so that they fit together smoothly.

### Continuity conditions

- **C0 continuity:** position is continuous; adjacent segments meet.
- **C1 continuity:** position and the tangent line are continuous.
- **C2 continuity:** position, tangent line, and curvature are continuous.

![Spline segments illustrating C0, C1, and C2 continuity]( /assets/module-c/lecture-11/spline-continuity.png)
<!-- slide 71 -->

### Curvature

- Curvature describes how sharply a curve bends.
- The lecture introduces curvature through the **osculating circle**: the circle that best approximates a differentiable curve at a point.
- If the osculating circle has radius `r`, curvature is:

\[
\kappa = \frac{1}{r}
\]

- Curvature is useful for deciding what speed the car should travel at each point on a spline. The tighter the curve, the more the path geometry constrains the achievable speed.

![Osculating circle and radius used to define curvature]( /assets/module-c/lecture-11/curvature-osculating-circle.png)
<!-- slide 73 -->

### Types of splines

The lecture lists several spline families:

- Cubic splines
- Bézier splines
- B-splines
- NURBS
- Clothoids

## 6. Clothoids and dynamically feasible trajectories

### Clothoid definition and intuition

- A **clothoid** is also known as an Euler spiral, Spiros, or Cornu spiral.
- It is posture-continuous, with state `(x, y, θ, κ)`.
- Its defining property is that curvature changes linearly with curve length:

\[
\kappa(s) = \kappa_0 + a s
\]

- `κ` is curvature, `s` is arc length, `κ₀` is the initial curvature, and `a` is the rate of curvature change with arc length.
- A generalized clothoid can use a polynomial curvature profile rather than only a linear one. Planning then becomes a problem of solving for the polynomial parameters.

![Clothoid with curvature changing along arc length]( /assets/module-c/lecture-11/clothoid-curvature.png)
<!-- slide 76 -->

### Connection to vehicle dynamics

- With the kinematic bicycle (single-track) model, a linear curvature characteristic corresponds to steering the front wheel of the Ackermann vehicle with **constant steering velocity**.
- The lecture treats this as a reasonable assumption for the vehicle.
- Curvature is added to the state vector:

\[
\mathbf{x} = [x,\ y,\ \theta,\ \kappa]
\]

- The lecture notes that curvature can be approximated by `δ/L` because the steering angle `δ` is usually small, where `L` is the wheelbase.
- Steering velocity is `\dot{\delta}`.

### Choosing a polynomial for curvature

- The original linear-curvature formulation does not provide enough parameters to satisfy all desired endpoint constraints.
- Velocity constraints are ignored in this discussion because the model uses kinematic dynamics.
- Initial position and heading are straightforward to specify.
- The remaining constraints include:
  - Initial curvature, because the steering wheel can be moved without moving the vehicle.
  - The required end state.
- A **cubic or higher-degree polynomial**, usually a **quintic polynomial**, is therefore used to represent curvature.

The polynomial parameter vector is selected so the resulting curve satisfies the boundary conditions. The exact coefficient equations are not legible in the extracted slide text [?].

### Reparameterizing the dynamics by arc length

- Once curvature is included in the state/input formulation, the final curvature dynamics equation can be omitted from the remaining system.
- The other equations are homogeneous to first degree in linear velocity `v`.
- Dividing by `v` and changing the independent variable from time `t` to arc length `s` gives states expressed as functions of `s` and the polynomial parameter vector.
- The resulting integrals are less convenient analytically.
- The lecture proposes **Forward Euler discretization** using increments `ds`.
- After this change of variables, the polynomial parameter vector is the remaining unknown.

### Optimizing the clothoid parameters

- Formulate an optimization problem whose variables are the polynomial parameters.
- The objective and constraints encode the desired trajectory and endpoint conditions.
- The lecture notes that Newton's method can be used if the Jacobian is derived; `scipy.optimize.minimize` is another option.
- Optimization can be numerically sensitive because the parameter-vector components may have very different magnitudes. Reparameterizing the vector can improve stability.
- An example optimizes a spiral to reach goal pose `[10, 10, 0, 0]`, using `scipy.optimize.minimize`.

![Clothoid optimization progressing toward the goal pose]( /assets/module-c/lecture-11/clothoid-optimization.png)
<!-- slide 82 -->

### A path versus a trajectory

- A spline describes the **shape** of a path.
- Shape alone does not fully define a racing strategy: the vehicle also needs a speed along the path.
- A **trajectory** is a path defined by a spline together with a velocity profile.
- The car's top speed at a point is constrained by the spline's curvature at that point.

![Spline path paired with a velocity profile]( /assets/module-c/lecture-11/spline-velocity-profile.png)
<!-- slide 84 -->

### Practical notes on using clothoids

- Plan in the vehicle's **local frame** to reduce computation. The initial state is set to all zeros.
- Integration still produces a trajectory of full states.
- Track the trajectory with a feedback controller such as Pure Pursuit. Feedback corrects tracking errors.
- A velocity profile can be created from the clothoid's curvature, or the planner can track the closest velocity available on a global reference.

## 7. Sampling clothoids and state-lattice planning

### Clothoids as a sampling-based planner

A sampling-based clothoid planner can be constructed in four stages:

1. Create a grid of possible final states in the car's local frame.
   - Final states can be sampled uniformly or with another sampling strategy.
2. Generate a clothoid connecting the initial state to each selected final state.
   - These candidate clothoids are called **motion primitives**.
3. Assign a cost to each clothoid.
   - Reject or penalize primitives that intersect obstacles.
   - Evaluate physical properties such as maximum curvature.
4. Use a receding-horizon planning loop similar to the local RRT planner.
   - Trajectory generation can run more slowly than trajectory tracking.
   - For example, generation could run once for every ten tracking steps.

![Sampled final states and their corresponding clothoid motion primitives]( /assets/module-c/lecture-11/clothoid-motion-primitives.png)
<!-- slide 87 -->

### Lookup table for clothoid solutions

- Computation time increases as the number of motion primitives increases.
- Online optimization is not efficient enough for a large number of primitives.
- Because a clothoid can be recovered from **five parameters**, the lecture proposes precomputing solutions in a lookup table.
- The lookup dimensions are the final state's position, heading, and curvature.
- The stored values are the five parameters for the corresponding clothoid.
- A lookup is easier to accelerate than solving an optimization problem online.

The example lookup-table ranges are:

| Dimension | Lower bound | Upper bound | Resolution |
|---|---:|---:|---:|
| `x` | 0.5 m | 10 m | 0.1 m |
| `y` | -10 m | 10 m | 0.1 m |
| `θ` | -π/2 rad | π/2 rad | 0.01 rad |
| `κ` | -1.0 | 1.0 | 0.01 |

![Clothoid lookup-table dimensions and planner example]( /assets/module-c/lecture-11/clothoid-lookup-table.png)
<!-- slide 90 -->

### State lattice

- A **state lattice** extends the uniform grid idea.
- Nodes are placed one unit length apart.
- Each node is connected to its neighbouring 24 nodes.
- The nodes span the environment in which the robot operates.
- After the nodes are created, the edges are replaced by clothoids.
- **C2 continuity** is ensured at each node for a pair of consecutive edges.

![State lattice with clothoid edges connecting neighbouring states]( /assets/module-c/lecture-11/state-lattice.png)
<!-- slide 92 -->

### Conformal state lattice

- An Ackermann vehicle is **non-holonomic**, so many nodes in a general state lattice may represent invalid or unreachable configurations.
- If the environment is structured into lanes, the graph can be expanded in only one direction.
- This produces a denser lattice of valid nodes and improves planning around obstacles.

### State-lattice planning trade-offs

The lecture contrasts several planning approaches:

- **Lattice planning**
  - Robust and fast.
  - Has a quality trade-off between computation time and discretization.
  - The listed limitation is that complex maneuvers are not possible, making the approach suitable for motorway-like settings.
- **Optimization**
  - Can produce smooth paths without discretization issues.
  - Is computationally expensive.
  - Requires a convex problem description.
  - Some parts can be precomputed.
- **Graph-search approaches**
  - Include one-layer and N-layer graph-search formulations.
  - The lecture cites examples including Werling (2010), Hu (2018), McNaughton (2011), and Gu (2013).

![Comparison of lattice, optimization, and graph-search planning approaches]( /assets/module-c/lecture-11/planner-approach-comparison.png)
<!-- slide 98 -->

## 8. Advanced graph-based local planning

### Overall graph-based planning idea

The graph-based planner follows the same general motion-planning pattern:

1. Transform the planning problem into a representation that can be searched.
2. Calculate costs for candidate states or transitions.
3. Run graph search to find a minimum-cost route through the representation.

The lecture's example is based on T. Stahl et al., “Multilayer Graph-Based Trajectory Planning for Race Vehicles in Dynamic Scenarios” (2019).

### Offline preparation

The offline stage uses racetrack map information, such as:

- Inner and outer track bounds.
- Track width.
- If available, a map of friction values.

It then:

- Generates a state lattice.
- Calculates costs.
- Calculates splines for transitions.

#### Frenét-space lattice

- The state lattice is defined in **Frenét space** along a reference line.
- The Frenét frame is spanned by the **tangential vector** `t` and **normal vector** `n` at each point on the reference line.
- The reference line is a continuous, differentiable curve; the frame provides coordinates relative to that line.

![Frenét frame with tangential and normal directions along a reference line]( /assets/module-c/lecture-11/frenet-frame.png)
<!-- slide 101 -->

#### Spline transitions and offline costs

- Cubic polynomials describe a **C1-continuous** transition between each pair of poses.
- The `x` and `y` coordinate courses are each represented by a cubic polynomial `p(μ)`.
- The coefficients are chosen to satisfy start- and end-pose constraints.
- The lecture also shows additional constraints involving adjacent splines; the exact displayed equations are not fully recoverable from the slide text [?].

The offline cost description includes:

- `κᵢⱼ`: average curvature.
- `Δκᵢⱼ`: range of curvature.
- `d_lat, j`: lateral offset of the spline segment's endpoint `j` from the race line.
- `w`: weights.
- `sᵢⱼ`: path-segment length, used to scale the cost so candidate segments can be compared directly.

![Offline spline generation and cost calculation for graph edges]( /assets/module-c/lecture-11/offline-spline-costs.png)
<!-- slide 104 -->

### Online planning

The online stage repeatedly:

- Fetches updates.
- Uses a dynamic-object list.
- Sets a local node template and action template.
- Calculates curvature for each primitive and forms continuous splines.
- Executes graph search.
- Calculates a velocity profile.

#### Local node and action templates

- Build the **local node template** by filtering edges from the full graph according to the planning horizon.
- Action templates include:
  - Driving straight.
  - Overtaking left.
  - Overtaking right.
- The behavioral planner subsequently selects among these actions and dismisses invalid trajectories.

#### Collision and obstacle handling

- The planner filters or removes edges rather than assigning them infinite weight.
- This enables faster blocking detection and faster search.
- It also avoids duplicate collision checks when multiple objects occupy the same region.
- Removing a node automatically removes all connected edges.
- Checking collision at a single node is substantially less computationally expensive than checking collision along an edge.

![Online graph filtering and local action-template construction]( /assets/module-c/lecture-11/online-local-graph.png)
<!-- slide 108 -->

#### Opponent prediction

- Opponent prediction affects the quality of the local node template.
- Better predictions lead to better path planning.
- The lecture describes a data-based approach using:
  - LSTM + CNN.
  - Online learning and adaptation.

#### Graph search and virtual goal nodes

- The online planner uses a shortest-path search, specifically **Dijkstra's algorithm** in the illustrated formulation.
- The aim is to reach a node on the race line in the destination layer.
- The desired goal node may be occupied by an obstacle.
- A **virtual goal node** is therefore introduced and connected to candidate nodes in the goal layer.
- Virtual edges are used only for graph search; they are not part of the resulting drivable path.
- Their costs are weighted according to each candidate node's offset from the race line, expressing a preference for returning toward the reference line.

![Start node, destination layer, and virtual goal-node connections]( /assets/module-c/lecture-11/virtual-goal-node.png)
<!-- slide 112 -->

#### Continuous spline quality

- The lecture notes that offline-computed splines do not necessarily provide **C2 continuity**.
- C2 continuity requires the first and second derivatives to be continuous.
- Additional constraints on adjacent cubic splines and heading constraints at the start and end of a spline chain are used to improve continuity.

#### Velocity profile

The online velocity-profile stage can use:

- A forward/backward solver approach, as used by the global raceline planner.
- An optimization approach.
- Sequential Quadratic Programming (SQP).
- Energy-demand terms.
- Vehicle-dynamics approximations.

## Key Takeaways

- Motion planning converts a robot's configuration-space problem into a representation—such as a tree, grid, or graph—that can be searched.
- The local planner generates dynamically viable, collision-free trajectories over a finite horizon; the controller tracks them.
- **RRT** incrementally grows a tree by sampling a target, finding the nearest node, steering toward the sample, and accepting collision-free extensions.
- RRT is **probabilistically complete**, but standard RRT is not optimal.
- A race-car RRT needs vehicle-aware steering and collision checking; its edges should represent the generated trajectory, not just a geometric line.
- A spline is a piecewise-polynomial path. C0, C1, and C2 continuity respectively preserve position; position and tangent; and position, tangent, and curvature.
- Curvature is the inverse radius of the osculating circle:

\[
\boxed{\kappa = \frac{1}{r}}
\]

- A clothoid has curvature that varies linearly with arc length:

\[
\boxed{\kappa(s)=\kappa_0+a s}
\]

- A **trajectory** combines path geometry with a velocity profile; curvature constrains the speed that can be used along the path.
- Clothoid motion primitives, lookup tables, state lattices, and multilayer graph search provide structured ways to generate and select feasible local trajectories.
- In graph-based racing planners, offline map/lattice/spline preparation supports online obstacle-aware search and velocity-profile generation.
