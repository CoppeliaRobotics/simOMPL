# simOMPL-2: pure-Lua OMPL planning for CoppeliaSim

`simOMPL-2` is a pure-Lua shim for CoppeliaSim that exposes the
[ompl-lua](https://github.com/CoppeliaRobotics/ompl-lua) LuaRock (OMPL 2.x) and adds the
CoppeliaSim-specific pieces:

- state spaces bound to scene objects and joints,
- reading and writing states from/to the scene,
- collision-based state validity checking,
- dummy-pair goals,
- marker-based drawing and path helpers.

There is **no C++ plugin anymore**: the repository installs only Lua files.
`ompl.base` and `ompl.geometric` are provided by the ompl-lua LuaRock; this
project adds `ompl.sim` and a small compatibility layer on top of the
ompl-lua userdata types. The old task-centric simOMPL-2 API is not preserved,
and the older OMPL 1.x `simOMPL` plugin remains a separate project.

Load the module with:

```lua
local ompl = require 'simOMPL-2'
local ob = ompl.base         -- native OMPL base API (from ompl-lua)
local og = ompl.geometric    -- native OMPL geometric API (from ompl-lua)
local osim = ompl.sim        -- CoppeliaSim bindings (provided here)
```

Loading `simOMPL-2` also loads and patches the shared `ompl` module. If a
script needs the compatibility behavior described below (`solve` returning
`solved, status`, bound-space helpers, etc.), it must `require 'simOMPL-2'`
(not just `require 'ompl'`).

## Contents

- [Requirements and installation](#requirements-and-installation)
- [Quick start](#quick-start)
- [CoppeliaSim-bound state spaces](#coppeliasim-bound-state-spaces)
- [State validity checking](#state-validity-checking)
- [Dummy-pair goals](#dummy-pair-goals)
- [Projections and drawing](#projections-and-drawing)
- [Compatibility behavior](#compatibility-behavior)
- [Removed API and migration](#removed-api-and-migration)
- [Conventions and caveats](#conventions-and-caveats)
- [Performance notes](#performance-notes)
- [Examples](#examples)
- [Tests](#tests)

## Requirements and installation

### Runtime requirements

- CoppeliaSim 4.5.1.7 or newer (CMake requires that version; tested with
  CoppeliaSim 4.11 builds).
- The **ompl-lua LuaRock** installed in the simulator's LuaRocks tree, for the
  simulator's Lua 5.4 runtime. The simulator must be able to resolve:

  ```text
  <app>/Contents/Resources/luarocks/share/lua/5.4/ompl.lua
  <app>/Contents/Resources/luarocks/lib/lua/5.4/ompl/core.so
  ```

  Here `<app>` is the directory containing `coppeliaSim.app` on macOS (for
  example `devel/Output/CoppeliaSim_Lite_V4_11_0_rev2_macOS27_arm64`). On
  Linux/Windows the resources live directly in the install tree. Without the
  rock, `require 'simOMPL-2'` fails because `require 'ompl'` cannot be
  resolved.

### Installing the ompl-lua rock

Build and install the rock from an ompl-lua checkout (the rock is not on
LuaRocks yet, so use `luarocks make` rather than `luarocks install`):

```sh
cd /path/to/ompl-lua

luarocks --lua-version 5.4 --lua-dir /path/to/lua-5.4 \
  --tree <app>/Contents/Resources/luarocks \
  make ompl-lua-0.1.0-1.rockspec
```

- `--lua-version 5.4` is required; ompl-lua supports Lua `>= 5.4, < 5.5`.
- `--lua-dir` points at the Lua 5.4 installation used to build the C module
  (for example `/opt/homebrew/opt/lua@5.4` on Apple Silicon). It can be
  omitted if the host LuaRocks is already configured for Lua 5.4.
- `--tree` must be the simulator's LuaRocks tree. The install places
  `ompl.lua` under `share/lua/5.4/` and `ompl/core.so` under `lib/lua/5.4/`,
  plus rock metadata under `lib/luarocks/rocks-5.4/ompl-lua/`.
- Building the rock needs Lua 5.4 headers, a C++17 compiler, CMake, Boost and
  Eigen3; by default it fetches and statically links OMPL 2.0.3. These are
  build requirements of ompl-lua, **not** of simOMPL-2. See the
  [ompl-lua README](https://github.com/CoppeliaRobotics/ompl-lua#readme) for `OMPL_ROOT`, private trees and
  full details.

### Installing simOMPL-2

`simOMPL-2` itself is pure Lua and needs no compilation and no C++
dependencies (no Boost, Eigen, OMPL build or stub generator). Its
`CMakeLists.txt` only uses `coppeliasim_add_lua` and
`coppeliasim_add_lua_directory`, and installs:

```text
<app>/Contents/Resources/lua/simOMPL-2.lua
<app>/Contents/Resources/lua/simOMPL-2/util.lua
<app>/Contents/Resources/lua/simOMPL-2/compat.lua
<app>/Contents/Resources/lua/simOMPL-2/sim/init.lua
<app>/Contents/Resources/lua/simOMPL-2/sim/StateSpace.lua
<app>/Contents/Resources/lua/simOMPL-2/sim/StateValidityChecker.lua
<app>/Contents/Resources/lua/simOMPL-2/sim/Goal.lua
<app>/Contents/Resources/lua/simOMPL-2/sim/Drawing.lua
```

No plugin library, generated typecheck file, stub or API documentation is
produced or installed; `README.md` and the Lua sources are the reference.

Standalone configure/install from inside the CoppeliaSim source tree:

```sh
cd devel/Source/programming/simOMPL-2
cmake -S . -B build \
  -DCOPPELIASIM_ROOT_DIR=/path/to/CoppeliaSim_<flavor>_<version>_<platform>
cmake --install build
```

`COPPELIASIM_ROOT_DIR` is the directory that contains `coppeliaSim.app` (the
same prefix the superbuild installs into, for example
`devel/Output/CoppeliaSim_Lite_V4_11_0_rev2_macOS27_arm64`). The CMake module
finds the CoppeliaSim headers next to this project (`../include`); pass
`-DCOPPELIASIM_INCLUDE_DIR=/path/to/Source/programming/include` if the project
is checked out elsewhere. When the project is built as part of the CoppeliaSim
superbuild, it is configured and installed with the other programming modules
and requires no extra step. Installing simOMPL-2 does **not** install the
ompl-lua rock; install the rock separately as shown above.

## Quick start

All examples use the `ompl.base` / `ompl.geometric` namespace style (aliased
`ob` / `og`) and the CoppeliaSim extension `ompl.sim` (aliased `osim`).

### Plain OMPL planning

```lua
local ompl = require 'simOMPL-2'
local ob, og = ompl.base, ompl.geometric

local space = ob.SE2StateSpace()          -- state = {x, y, yaw}
space:setBounds(-1, 1)

local si = ob.SpaceInformation(space)
si:setStateValidityChecker(function(state)
    local r = state:getReals()
    -- Keep a small obstacle in the middle of the workspace.
    return not (math.abs(r[1]) < 0.2 and math.abs(r[2]) < 0.2)
end)
si:setup()

local pd = ob.ProblemDefinition(si)
pd:setStartAndGoalStates({-0.8, -0.8, 0}, {0.8, 0.8, 0})

local planner = og.RRTConnect(si)         -- sampleable GoalState is supported
planner:setProblemDefinition(pd)

local solved, status = planner:solve(2.0) -- returns solved, ob.PlannerStatus
print('status:', status:asString())
if solved then
    local path = pd:getSolutionPath()
    local simplifier = og.PathSimplifier(si)
    simplifier:simplifyMax(path)
    path:interpolate(100)
    print(('path length: %.3f, states: %d'):format(path:length(), path:getStateCount()))
end
```

`Planner:solve` and `SimpleSetup:solve` return two values:
`(solved: boolean, status: ob.PlannerStatus)`. `status:isSolved()`,
`status:isExact()` and `status:asString()` are available. When the time
argument is omitted, the compatibility layer uses a 1.0 second budget. A
`ob.PlannerTerminationCondition` can be passed instead of a number.

### `SimpleSetup` and termination conditions

```lua
local ss = og.SimpleSetup(space)
ss:setStateValidityChecker(function(state) return true end)
ss:setStartAndGoalStates({-0.8, -0.8, 0}, {0.8, 0.8, 0})
ss:setPlanner(og.RRTstar(ss:getSpaceInformation()))

local PTC = ob.PlannerTerminationCondition
local solved, status = ss:solve(PTC:timed(2.0))
if solved then
    ss:simplifySolution(0.2)   -- > 0: bounded simplification; nil/0 runs simplifyMax
    local path = ss:getSolutionPath()
end
```

For an optimizing planner such as `RRTstar`, simOMPL-2 installs a default
`PathLengthOptimizationObjective` if the problem has no objective yet (see
[Compatibility behavior](#compatibility-behavior)).

### CoppeliaSim-bound planning

The example below assumes a scene containing `/robot` (with a child dummy
`/robot/tip`), `/obstacle`, and `/goal`. Adjust the object paths to your
scene.

```lua
local sim = require 'sim-2'
local ompl = require 'simOMPL-2'
local ob, og = ompl.base, ompl.geometric
local osim = ompl.sim

local robot = sim.scene:getObject('/robot')
local robotTip = sim.scene:getObject('/robot/tip')   -- moves with the robot
local obstacle = sim.scene:getObject('/obstacle')
local goalDummy = sim.scene:getObject('/goal')

local space = osim.Pose2DStateSpace(
    'robotPose', robot,
    {-2, -2}, {2, 2},   -- x/y bounds (the state is {x, y, yaw})
    true,               -- use this component for the default projection
    1.0,                -- component weight
    -1)                 -- reference frame: -1 = world

local si = ob.SpaceInformation(space)
si:setStateValidityChecker(osim.StateValidityChecker(si, {
    robot, obstacle,    -- flat collider/collidee pair list
}))
si:setup()

local pd = ob.ProblemDefinition(si)
pd:addStartState(space:readState())   -- current robot pose

pd:setGoal(osim.DummyPairGoal(
    si, robotTip, goalDummy,
    0.01,              -- tolerance (scene units)
    {1, 1, 1, 0.1},    -- metric: x, y, z and angle weights
    -1))               -- reference frame: -1 = world

local planner = og.RRT(si)            -- dummy-pair goals need an any-goal planner
planner:setProblemDefinition(pd)

local solved, status = planner:solve(5.0)
print('status:', status:asString())
if solved then
    local path = pd:getSolutionPath()
    print(('states: %d, length: %.3f'):format(path:getStateCount(), path:length()))
    -- Replay the path in the scene. The states are independent copies; the
    -- validity/goal callbacks restored the robot to its original pose after
    -- planning, so writing them here actually moves the robot.
    for i = 0, path:getStateCount() - 1 do
        space:writeState(path:getState(i))
        -- optionally step the simulation or inspect the robot pose here
    end
end
```

Notes:

- The robot dummy must actually move when the robot state is written (make it
  a child of the robot, or use the bound robot object itself as in
  `tests/lua/test_sim_collision.lua`), otherwise the goal distance cannot
  change.
- `RRTConnect` and the other sampleable-goal planners reject a
  `DummyPairGoal`; use `RRT`, `RRTstar`, `KPIECE1`, `STRIDE`, `PDST`, `SST`,
  `LazyRRT`, `RLRT`, `LBTRRT`, etc., or use a `GoalState`/`GoalStates` goal.
  See [Sampleable-goal planners](#sampleable-goal-planners).
- For a sampleable goal read from the goal dummy, you can instead do:

  ```lua
  local goalState = space:readState(goalDummy) -- uses the space's type and frame
  pd:setGoalState(goalState, 0.01)             -- creates an ob.GoalState
  local planner = og.RRTConnect(si)            -- sampleable-goal planner
  planner:setProblemDefinition(pd)
  ```

### Drawing a path and planner data

Drawing helpers require a **3D** projection. A bound `Position3D`/`Pose3D`
space with `useForProjection = true` has a 3D default projection out of the
box:

```lua
local sim = require 'sim-2'
local ompl = require 'simOMPL-2'
local ob, og = ompl.base, ompl.geometric
local osim = ompl.sim

local tool = sim.scene:createObject{type = 'shape', cube = {size = {0.1, 0.1, 0.1}}}
tool:setPosition({-1, -1, -1})

local space = osim.Position3DStateSpace(
    'toolTip', tool, {-1.5, -1.5, -1.5}, {1.5, 1.5, 1.5},
    true, 1.0, -1)
local si = ob.SpaceInformation(space)
si:setStateValidityChecker(function() return true end)
si:setup()

local pd = ob.ProblemDefinition(si)
pd:setStartAndGoalStates({-1, -1, -1}, {1, 1, 1})
local planner = og.RRTConnect(si)
planner:setProblemDefinition(pd)

local pathMarkers, graphMarkers
if planner:solve(2.0) then
    local path = pd:getSolutionPath()
    print(osim.projectedPathLength(path))            -- equals path:length() here

    pathMarkers = osim.drawPath(path, {lineSize = 0.01, color = 'red'})
    graphMarkers = osim.drawPlannerData(planner:getPlannerData(), {
        pointSize = 0.02,
        lineSize = 0.01,
        color = {0.5, 0.5, 0.5},
        startColor = {0, 1, 0},
        goalColor = {1, 0, 0},
    })
end

if pathMarkers then osim.removeDrawingObjects(pathMarkers) end
if graphMarkers then osim.removeDrawingObjects(graphMarkers) end
```

`drawPath` returns a one-element marker table; `drawPlannerData` returns
`{points, lines, starts, goals}`. `removeMarkers` and
`removeDrawingObjects` are aliases. For a 2D space such as `Pose2DStateSpace`,
register an explicit 3D default projection before drawing (for example
`{x, y, yaw}`); see [Projections and drawing](#projections-and-drawing).

## CoppeliaSim-bound state spaces

All bound constructors are on `ompl.sim` (`osim`). They build regular
ompl-lua state spaces (`SE2`, `SE3`, `RealVector`, `SO2`, `Dubins`,
`Compound`) and attach CoppeliaSim binding metadata; the returned objects
support the normal OMPL methods (`getDimension`, `getSubspaceCount`,
`distance`, `interpolate`, `setup`, ...).

### Constructors and argument order

| Constructor | Arguments |
|---|---|
| `osim.Pose2DStateSpace` | `(name, object, low, high, useForProjection, weight, ref)` |
| `osim.Position2DStateSpace` | `(name, object, low, high, useForProjection, weight, ref)` |
| `osim.Position3DStateSpace` | `(name, object, low, high, useForProjection, weight, ref)` |
| `osim.Pose3DStateSpace` | `(name, object, low, high, useForProjection, weight, ref)` |
| `osim.JointStateSpace` | `(name, joint, useForProjection, weight)` |
| `osim.CyclicJointStateSpace` | `(name, joint, useForProjection, weight)` |
| `osim.DubinsStateSpace` | `(name, object, low, high, useForProjection, weight, ref, radius, symmetric)` |
| `osim.StateSpaceForJoint` | `(name, joint, useForProjection, weight)` |
| `osim.StateSpaceForJoints` | `(jointHandles, useForProjection, weights, names)` |

Argument semantics:

- `name`: optional display name (`nil` or `''` skips `setName`).
- `object` / `joint`: a `sim-2` object (e.g. `sim.scene:getObject('/robot')`)
  or an integer handle. Joint constructors expect a joint object/handle.
- `low`, `high`: required arrays of numbers for object-bound spaces. Their
  length is the number of **bound position coordinates**, not the full state
  dimension: `Position2D`/`Pose2D`/`Dubins` = 2, `Position3D`/`Pose3D` = 3.
  `JointStateSpace` reads its bounds directly from the joint's `bounds`
  property (a two-element `{lower, upper}` table) instead of constructor
  arguments; `CyclicJointStateSpace` takes no bounds (the joint must be
  cyclic).
- `useForProjection`: boolean. The first bound component with
  `useForProjection = true` is used for the automatic default projection;
  if none is set, the first bound component is used. For
  `StateSpaceForJoints` this is a **table** of booleans indexed like
  `jointHandles`.
- `weight`: positive component weight, default `1.0`. It is the default
  weight used by `CompoundStateSpace:addSubspace(component)` and is returned
  by `space:getComponentWeight()`.
- `ref`: reference object (object/handle) for object-bound spaces; `-1` or
  `nil` means the world frame. Joints ignore `ref`.
- `DubinsStateSpace` additionally takes `radius` (default `0.05`, must be
  positive) and `symmetric` (default `false`).
- `StateSpaceForJoint` auto-selects `CyclicJointStateSpace` when the joint is
  cyclic, otherwise `JointStateSpace` (which reads the joint's lower/upper
  bounds; error if the joint has no bounds). It accepts a joint object or
  handle.
- `StateSpaceForJoints` builds a `CompoundStateSpace` of joint subspaces.
  `jointHandles` is a table of joint objects/handles; `useForProjection` and
  `weights` are optional tables per joint; `names` is an optional table of
  names (default: the joint object name, then `joint<i>`). It returns the
  compound space with an automatic projection installed.
- Historical aliases: `osim.setStateSpaceForJoints` =
  `osim.StateSpaceForJoints`, `osim.createStateSpaceForJoint` =
  `osim.StateSpaceForJoint`.

### State layouts, bounds and dimensions

The real vector layout (`state:getReals()`) is:

| Bound constructor | State reals (1-based Lua indices) | `low`/`high` length | Automatic projection |
|---|---|---|---|
| `Position2DStateSpace` | `{x, y}` | 2 | 2D: x, y |
| `Position3DStateSpace` | `{x, y, z}` | 3 | 3D: x, y, z |
| `Pose2DStateSpace` | `{x, y, yaw}` | 2 | 2D: x, y |
| `Pose3DStateSpace` | `{x, y, z, qx, qy, qz, qw}` | 3 | 3D: x, y, z |
| `JointStateSpace` | `{value}` | from `joint.bounds` | 1D: joint value |
| `CyclicJointStateSpace` | `{angle}` | none | 1D: joint angle |
| `DubinsStateSpace` | `{x, y, yaw}` | 2 | 2D: x, y |
| `StateSpaceForJoints` result | concatenation of subspace reals, in order | per subspace | dimension of the selected component |

So a `Pose2DStateSpace` has state dimension 3 but is constructed with two
bounds `(x, y)`; the yaw component is an unbounded `SE2` angle. A
`Pose3DStateSpace` has state dimension 7 but is constructed with three bounds
`(x, y, z)`, and the quaternion is `{qx, qy, qz, qw}` (test values use this
order).

Native ompl-lua spaces use the same real layouts: `SE2` = `{x, y, yaw}`,
`SE3` = `{x, y, z, qx, qy, qz, qw}`, `SO2` = `{angle}`, `SO3` = `{qx, qy, qz, qw}`,
`Dubins`/`ReedsShepp` = `{x, y, yaw}`, `RealVector` = n values and `Compound`
= concatenation of subspace reals. `ob.State(space, {...})`, `setReals`,
`getReals`, `copyToReals` and `copyFromReals` all use these layouts.

States must satisfy bounds; OMPL does not clamp automatically. Use
`space:enforceBounds(state)` / `si:enforceBounds(state)` or keep generated
values inside `low`/`high`.

### Reading and writing states

Bound spaces (and all objects exposed through the shim) provide these
overloads; the functional forms on `osim` are equivalent:

| Call | Behavior |
|---|---|
| `space:readState()` | new `State` read from the bound object/joint |
| `space:readState(state)` | fill an existing `State` from the bound object/joint |
| `space:readState(object)` | new `State` read from another object/handle |
| `space:readState(object, state)` | fill `state` from another object/handle |
| `space:readState(state, object)` | same; `State` first is also accepted |
| `space:writeState(stateOrVector)` | write a `State` or a table of reals to the bound object(s) |
| `osim.readState(space, ...)` | functional form of the overloads above |
| `osim.writeState(space, stateOrVector)` | functional form of `writeState` |

Examples:

```lua
local current = space:readState()             -- new State from the robot
space:readState(current)                      -- fill an existing State
local fromGoal = space:readState(goalDummy)   -- read the goal dummy instead
local filled = ob.State(space)
space:readState(goalDummy, filled)            -- object, state
space:readState(filled, goalDummy)            -- state, object (equivalent)
osim.writeState(space, {0.4, -0.5, 0.2})      -- vector table accepted
```

Rules and reference frames:

- `readState()`/`writeState(state)` use the object/joint passed at construction
  (the "bound object").
- A source-object override is only supported for state spaces with a **single
  bound component** (individual bound classes and a single-joint
  `StateSpaceForJoint` result). `readState()`/`writeState()` without an
  override work for compound spaces: all leaves are read/written in subspace
  order. `space:readState(otherObject)` on a compound/multi-leaf space raises
  an error; read with a separate single-component space and combine states if
  needed.
- The object override reuses the bound space's type and **reference frame**;
  it only changes which object is read. It does not use the source object's
  own binding.
- For `Pose2DStateSpace` / `DubinsStateSpace`, yaw is extracted from the object
  quaternion (ZYX Euler). Writing replaces x/y/yaw and preserves the current
  z, roll and pitch. `Pose3DStateSpace` writes the full position and
  quaternion. `Position2DStateSpace` writes x/y and keeps z;
  `Position3DStateSpace` writes x/y/z.
- With a non-negative `ref`, positions (and orientations for pose spaces) are
  read and written **relative to that reference object**; with `-1`/`nil`
  they are absolute/world values. Joint values are not affected by `ref`.
- `space:writeState` returns the space; `readState` returns the `State`.
  States can be built without touching the scene using
  `ob.State(space, {...})`, `space:allocState()` + `state:setReals({...})`,
  or by reading from a source object. A newly allocated state is not
  populated from the scene; fill it before use.
- State I/O is automatically run in stepping mode, like all other simOMPL-2
  helpers. An explicit `writeState` keeps the scene state it writes;
  callback-invoking OMPL calls restore the bound scene state when they return
  (see "Embedded scripts, stepping and coroutine yields" below).
- The methods exist on all state-space userdata, but only spaces with
  simulator-bound components (`osim.hasBinding(space) == true`) actually
  read/write the scene.

### Joints and compound spaces

```lua
local sim = require 'sim-2'
local ompl = require 'simOMPL-2'
local osim = ompl.sim

local j1 = sim.scene:getObject('/robot/joint1')
local j2 = sim.scene:getObject('/robot/joint2')

-- Bounded joint space: bounds are read from the joint's "bounds" property.
local jointSpace = osim.JointStateSpace('joint1', j1, true, 0.5)

-- Auto-detect cyclic vs. bounded for one joint (bounds from the joint itself).
local auto = osim.StateSpaceForJoint('j1', j1, true, 0.5)
-- auto is an osim.JointStateSpace or osim.CyclicJointStateSpace

local space = osim.StateSpaceForJoints(
    {j1, j2},
    {true, false},          -- useForProjection, one entry per joint
    {1.0, 0.5},             -- weights
    {'joint1', 'joint2'})   -- optional names

print(space:getDimension(), space:getSubspaceCount())  -- 2, 2
print(space:getDefaultProjection():getDimension())     -- 1 (first selected joint)

local state = space:readState()        -- {j1, j2}
space:writeState({0.5, -0.2})          -- write both joints
osim.writeState(space, state)          -- restore
```

Joint values use the `sim-2` joint position property; the state contains
joint values in the same units/range as the joint. `JointStateSpace` and
`StateSpaceForJoint` read lower/upper bounds from the joint's `bounds`
(`float[2]`) property; they error if a non-cyclic joint has no explicit
lower/upper bounds.

Classification helpers:

- `space:getKind()` (or `osim.getKind(space)`): returns an
  `ob.StateSpaceKind` value. Bound spaces report `SimPose2D`, `SimPose3D`,
  `SimPosition2D`, `SimPosition3D`, `SimJoint`, `SimCyclicJoint`, `SimDubins`;
  native spaces report generic kinds; a compound reports `Compound` (or
  `SpaceTime` for `SpaceTimeStateSpace`). Numeric values are kept compatible
  with the old plugin: `realVector=71001`, `SO2=71002`, `SO3=71003`,
  `SE2=71004`, `SE3=71005`, `Dubins=71006`, `ReedsShepp=71007`,
  `Compound=71008`, `Discrete=71009`, `Time=71010`, `SpaceTime=71011`,
  `SimPosition2D=71012`, `SimPosition3D=71013`, `SimPose2D=71014`,
  `SimPose3D=71015`, `SimJoint=71016`, `SimCyclicJoint=71017`,
  `SimDubins=71018`. The table is exposed as `osim.StateSpaceKind`,
  `ob.StateSpaceKind` and `ompl.StateSpaceKind`.
- `space:isInstanceOf(osim.JointStateSpace)` (and the other bound class
  tables) compares the bound/generic kind; for native OMPL classes use the
  normal Lua/ompl-lua behavior.
- `space:getComponentWeight()` returns the weight passed to the bound
  constructor (default `1.0`).
- `osim.hasBinding(space)` is true when the space has at least one
  simulator-bound component.
- `CompoundStateSpace:addSubspace(subspace, weight)` accepts an omitted
  weight and then uses `subspace:getComponentWeight()` (default `1.0`);
  adding a subspace refreshes the automatic projection unless an explicit
  projection was registered.

## State validity checking

`osim.StateValidityChecker(si, collisionPairs)` creates a callable checker
bound to a `SpaceInformation` and a **flat collision-pair list**:

```lua
local checker = osim.StateValidityChecker(si, {
    robot, obstacle,          -- pair 1: collider, collidee
    robot, otherObstacle,     -- pair 2: collider, collidee
})
si:setStateValidityChecker(checker)
si:setup()

assert(si:isValid(space:readState()))
assert(checker:isValid({0.5, 0.25, 0})) -- also callable as checker(state)
```

- The list has an even number of entries; entries `2i-1` and `2i` form a
  collider/collidee pair. Entries may be `sim-2` objects or integer handles.
  A pair containing a negative handle (e.g. `-1`) is skipped, which can be
  used to temporarily disable a pair.
- `checker:getCollisionPairs()` returns a copy of the flat handle list;
  `checker:setCollisionPairs(list)` replaces it and returns the checker.
- `checker:isValid(state)` accepts a `State` or a table of reals. If there are
  no pairs it returns `true` without touching the scene.
- Collision detection is performed in Lua through the `sim-2` API
  (`collider:checkCollision(collidee)`), so the objects must be collision-enabled
  in the scene. This is not the old C++ collision checker.
- Before writing a candidate state, the checker saves the current state and
  the relative poses of object-bound components to their parents; after the
  checks (and on error) it restores them. Planning therefore does not leave
  the robot moved.
- The checker is also the object passed to `si:setStateValidityChecker`;
  `si:isValid(state)` then calls it. `checker:getSpaceInformation()`,
  `checker:isCallback()` (true) and `checker:isInstanceOf(osim.StateValidityChecker)`
  exist for ompl-lua interoperability. `checker:clearance(state)` always
  returns `0.0` (no clearance computation).
- For a pure-Lua validity rule that does not need scene collision detection,
  pass a plain function to `si:setStateValidityChecker(function(state) ... end)`
  or use `ob.StateValidityChecker(si, fn)`; a function is faster than
  applying states to the scene.

## Dummy-pair goals

`osim.DummyPairGoal(si, robotDummy, goalDummy, tolerance, metric, refDummy)`
creates an `ob.Goal` that measures the distance between two scene objects
while the candidate state is applied to the bound robot objects:

```lua
local goal = osim.DummyPairGoal(
    si,
    robotTip,        -- object (usually a dummy) that moves with the robot
    goalDummy,       -- fixed goal dummy/object
    0.01,            -- tolerance, default 0.001
    {1, 1, 1, 0.1},  -- metric {x, y, z, angle}, default {1, 1, 1, 0.1}
    -1)              -- reference object, default -1 (world frame)

goal:setTolerance(0.02)
local t = goal:getTolerance()         -- 0.02
local m = goal:getMetric()            -- {1, 1, 1, 0.1} (a copy)
goal:setMetric({1, 1, 0, 0.2})
```

- `robotDummy` and `goalDummy` are object/handle values. The robot dummy must
  follow the bound robot when the state is written (a child dummy of the
  robot, or the bound robot object itself). `refDummy` optionally defines a
  reference frame for both objects; `-1`/`nil` means world.
- `tolerance` is compared as `distance <= tolerance` in scene units. Default
  `0.001`.
- `metric` is a table of exactly four numbers `{x, y, z, angle}`. Position
  distance uses the weighted x/y/z differences. If the angle weight is
  non-zero, the geodesic angle between the two quaternions
  (`2*acos(|dot|)`) is weighted and combined in quadrature with the position
  distance. Set a position weight to `0` to ignore an axis.
- The distance callback temporarily applies the state to the scene and
  restores it afterwards (same guard as the collision checker), so it is
  safe with respect to scene state but runs in Lua for every evaluation.
- The goal has type `ob.GoalType.any`; it is not a sampleable goal. It exposes
  `isSatisfied(state)`, `distanceGoal(state)`, `getTolerance`,
  `setTolerance`, `getMetric` and `setMetric`. It is not a `GoalRegion`, so
  `getThreshold`/`setThreshold` do not apply; use tolerance methods.
- Requires a simulation-bound state space; otherwise construction errors.
- Setting the goal with `ProblemDefinition:setGoal` or `SimpleSetup:setGoal`
  installs a dummy-pair automatic projection (based on the metric's nonzero
  x/y/z weights, using the robot dummy position in the reference frame)
  unless an explicit default projection was registered. Setting a regular
  goal afterwards restores the simulation projection.
- Because the type is `any`, use an any-goal planner (`RRT`, `RRTstar`,
  `KPIECE1`, ...) with it. To use a sampleable-goal planner, use a
  `GoalState`/`GoalStates`/`GoalSampleableRegion` goal instead. See
  [Sampleable-goal planners](#sampleable-goal-planners).

## Projections and drawing

### Automatic and explicit projections

- Every bound state space registers an automatic default projection at
  construction. It projects the first component marked `useForProjection`
  (otherwise the first bound component) with dimension:
  `Position2D`/`Pose2D`/`Dubins` = 2, `Position3D`/`Pose3D` = 3,
  `Joint`/`CyclicJoint` = 1. Default cell size is `0.05` per dimension.
  For a pose space the projection uses the first `dim` reals, so `Pose2D`
  projects `{x, y}` and `Pose3D` projects `{x, y, z}`.
- `CompoundStateSpace:addSubspace` refreshes the automatic projection;
  `StateSpaceForJoints` does this for all its joint components.
- An explicit default projection registered with
  `space:registerDefaultProjection(projection)` is preserved and never
  replaced by automatic simulation/dummy projections. Register it before
  `SpaceInformation:setup()` (or before the first planner setup).
- For a 2D space you can register a 3D projection, e.g. to use the drawing
  helpers with a planar robot:

  ```lua
  space:registerDefaultProjection(ob.ProjectionEvaluator(space, 3, function(state)
      local r = state:getReals()
      return {r[1], r[2], r[3]}   -- x, y, yaw
  end))
  ```

- `ob.ProjectionEvaluator:fromSimulation(space)` creates a projection from the
  bound component(s) using the same selection rules; it errors if the space
  has no bound component.
- `osim.projectionSize(space)` returns the default projection dimension and
  errors if none is registered.
- Dummy-pair goals replace the automatic projection with a dummy-based one
  when set as the goal (unless the user registered an explicit projection).
  That projection's dimension is the number of nonzero x/y/z metric weights
  (at least 1).

Native ompl-lua state spaces (`SE2`, `SE3`, `RealVector`, etc.) get OMPL's
own default projections from ompl-lua; a plain `CompoundStateSpace` has none
until you register one.

### Drawing and path helpers

All helpers are in `osim`:

| Function | Notes |
|---|---|
| `osim.drawPath(path[, opts])` | Draws line segments between projected path states. `opts.lineSize` default `0.01`, `opts.color` default `'red'`, `opts.projection` default `space:getDefaultProjection()`. Returns `{marker}`. |
| `osim.drawPlannerData(data[, opts])` | Draws planner-data vertices, edges, starts and goals. `opts.pointSize` default `0.02`, `opts.lineSize` default `0.01`; `color`, `startColor`, `goalColor` default gray; `opts.projection` optional. Returns `{pointsMarker, linesMarker, startMarker, goalMarker}`. Start/goal spheres use `pointSize * 1.5`. |
| `osim.removeMarkers(markers)` | Removes a marker object, a marker handle, or a table of markers/handles; invalid markers are ignored. |
| `osim.removeDrawingObjects(markers)` | Historical alias of `removeMarkers`. |
| `osim.projectedPathLength(path[, projection])` | Sum of Euclidean distances between consecutive projected states; uses the default projection if omitted. |
| `osim.getProjectedPathLength(path[, projection])` | Alias of `projectedPathLength`. |
| `osim.getReversedPath(path)` | Returns a reversed **copy** of the path; the input is unchanged. |
| `osim.projectionSize(space)` | Dimension of the default projection. |
| `osim.getPathStateCount(path)` | `path:getStateCount()`. |
| `osim.getPathState(path, index)` | `path:getState(index)`; zero-based index, returns an independent copy. |
| `osim.setGoalStates(goal, states)` | Clears a `GoalStates` and adds a Lua list of states/vectors; returns the goal. |

Notes:

- All `osim` helpers are automatically run in stepping mode; drawing and path
  helpers do not need any manual stepping.
- `drawPath` and `drawPlannerData` require a projection with dimension 3
  (either the default projection or `opts.projection`). A 2D default
  projection raises a descriptive error; register a 3D projection or pass one
  explicitly.
- `drawPath` projects each state with the projection and joins consecutive
  points with line segments. `drawPlannerData` uses
  `PlannerData:numVertices()`, `getVertex(i):getState()`, `getEdges(i)`,
  `numStartVertices()`/`getStartIndex(i)` and
  `numGoalVertices()`/`getGoalIndex(i)` (all zero-based indices).
- Markers are created as local, non-selectable `sim-2` marker objects in the
  current scene. `opts.color` and `startColor`/`goalColor` accept color names
  (e.g. `'red'`), RGB tables (e.g. `{0.5, 0.5, 0.5}`) or `sim-2` color
  values. Each marker item has the same size in x, y and z (scene units).
- If you add line items to a marker directly (without `osim.drawPath`),
  remember that `marker:addItems` expects a `3 x 2n` column-wise matrix: one
  column per segment endpoint, ordered as the endpoints of consecutive
  segments. Build it with `sim.Matrix(points).T` from a list of `{x, y, z}`
  points; a flat list is interpreted column-wise in triples and can easily
  scramble the segments.
- Usage:

  ```lua
  local markers = osim.drawPath(path, {lineSize = 0.01, color = 'red'})
  local graph = osim.drawPlannerData(planner:getPlannerData(), {pointSize = 0.02})
  -- ...
  osim.removeDrawingObjects(markers)
  osim.removeMarkers(graph)
  ```

## Compatibility behavior

`require 'simOMPL-2'` installs `simOMPL-2/compat.lua` on the ompl-lua
userdata method tables. The retained behavior is:

### Solve results and planner validation

- `planner:solve([maxTimeOrPTC])` and `ss:solve([maxTimeOrPTC])` return
  `(solved, status)`: a boolean and an `ob.PlannerStatus` (a plain `solve`
  call via ompl-lua alone would return only the status). The time budget is
  `1.0` second when omitted; a number of seconds or a
  `ob.PlannerTerminationCondition` is accepted. `planner:getLastStatus()`
  returns the last status recorded by `Planner:solve` (or a default status
  before any solve); `ss:getLastPlannerStatus()` is ompl-lua's own status
  getter.
- Before starting OMPL's solver, the layer validates the problem and raises a
  clear error when:
  - the planner has no problem definition;
  - the problem definition has no goal;
  - the goal is a `GoalState` with no state set, or a `GoalStates` with no
    states;
  - the planner requires a sampleable goal but the goal is not a
    `GoalType.sampleableRegion` (see the planner list below).

  `Planner:solve` validates before calling the planner. `SimpleSetup:solve`
  validates the problem definition and goal before calling
  `SimpleSetup:setup()`, so a missing goal raises a descriptive error instead
  of entering OMPL's default-planner selection.
- `ProblemDefinition:setGoalState(state[, threshold])` creates a
  `GoalState`, optionally sets its threshold, and installs it via `setGoal`.
  `GoalState`/`GoalStates` are sampleable; `Goal`/`CallbackGoal`/
  `DummyPairGoal` are `GoalType.any`; `GoalRegion` is a region but not
  sampleable. `GoalSampleableRegion` is sampleable.
- `ProblemDefinition:hasOptimizationObjective()` returns whether an objective
  is set.
- Optimizing planners: if `planner:getSpecs().optimizingPaths` is true and
  the problem definition has no optimization objective, simOMPL-2 installs
  `ob.PathLengthOptimizationObjective(si)`. This happens in
  `planner:setProblemDefinition(pdef)` and again in `SimpleSetup:solve`. Set
  your own objective with `pdef:setOptimizationObjective(...)` or
  `ss:setOptimizationObjective(...)` before solving to override it.

### Paths, simplifier and goals

- `PathGeometric:getState(index)` and `PathGeometric:getStates()` return
  **independent owned copies** (ompl-lua itself returns non-owning views).
  A returned state remains valid if the path is later modified, and mutating
  it does not modify the path. `getStates()` returns a Lua array of copies;
  `path:setStates(states)` still accepts that array.
- `PathSimplifier` is constructed as `og.PathSimplifier(si)` or
  `og.PathSimplifier(si, goal)` or `og.PathSimplifier(si, goal, objective)`
  (missing optional arguments are handled).
- Default arguments applied by the compatibility layer:

  | Method | Defaults |
  |---|---|
  | `simplify(path, maxTime, atLeastOnce)` | `maxTime = 1.0`, `atLeastOnce = true` |
  | `reduceVertices(path, maxSteps, maxEmptySteps, rangeRatio)` | `0, 0, 0.33` |
  | `collapseCloseVertices(path, maxSteps, maxEmptySteps)` | `0, 0` |
  | `smoothBSpline(path, maxSteps, minChange)` | `5, 2.220446049250313e-16` |
  | `ropeShortcutPath(path, delta, equivalenceTolerance)` | `1.0, 0.1` |
  | `partialShortcutPath(path, maxSteps, maxEmptySteps, rangeRatio, snapToVertex)` | `0, 0, 0.33, 0.005` |
  | `findBetterGoal(path, maxTime, samplingAttempts, rangeRatio, snapToVertex)` | `1.0, 10, 0.33, 0.005` |

  `simplify` and `findBetterGoal` also accept a `PlannerTerminationCondition`
  in place of the time argument. Simplification queries return booleans
  (except `smoothBSpline`, which returns the simplifier object, as in
  ompl-lua) and modify `path` in place.
- `PathSimplifier:simplifyPath(path[, maxTime])` is the historical alias:
  omitted `maxTime` or a negative number runs `simplifyMax(path)`; otherwise
  it runs `simplify(path, maxTime)`.
- `PathSimplifier:setFreeStates(flag)` sets `freeStates` and returns the
  simplifier; `getFreeStates()` is available.
- `SimpleSetup:simplifySolution(duration)` returns a boolean
  (`haveSolutionPath()`). `nil` or a duration `<= 0` runs `simplifyMax`; a
  positive number or a `PlannerTerminationCondition` runs bounded
  simplification.
- `SimpleSetup:setPlannerAllocator(allocator)` accepts a function and calls
  it immediately with the space information to install the planner;
  `getPlannerAllocator()` returns it.
- `Goal:getState(index)` is a historical convenience: `GoalState:getState()`
  returns its state and `GoalStates:getState(index)` is equivalent to
  `getStateAt(index)` (zero-based). `GoalStates:addState`, `clear`,
  `getStateCount`, `hasStates` are from ompl-lua.
- `DummyPairGoal` adds `getTolerance`/`setTolerance` and
  `getMetric`/`setMetric`.
- `PlannerData:getEdgeWeight(a, b)` returns a **number** (or `nil` if the
  edge does not exist), unwrapping ompl-lua's `Cost` object.
- `ProblemDefinition` start-state helpers: `addStartState(state)`,
  `hasStartState(state)` returning `(found, zeroBasedIndex)`,
  `getStartState(index)` returning a copy, `clearStartStates()`,
  `setStartAndGoalStates(...)`, and `setGoalState(...)`. These wrappers keep
  a Lua-side copy of the starts added through them.
- `ProblemDefinition:setGoal`, `ProblemDefinition:setGoalState`,
  `ProblemDefinition:setStartAndGoalStates`, `SimpleSetup:setGoal`,
  `SimpleSetup:setGoalState` and `SimpleSetup:setStartAndGoalStates` refresh
  the automatic projection (simulation projection for regular goals,
  dummy-pair projection for a `DummyPairGoal`), unless the user registered an
  explicit projection.

### State spaces and types

- `ob.State` is callable (`ob.State(space)`, `ob.State(space, reals)`) and
  adds `ob.State:isstate(value)`.
- `ob.StateSpaceKind` / `ompl.StateSpaceKind` / `osim.StateSpaceKind` are the
  compatibility table with the numeric values listed above;
  `space:getKind()`, `space:getComponentWeight()` and
  `space:isInstanceOf(classTable)` are installed on state-space userdata.
- `ompl.GoalType`, `ompl.PlannerStatus`, `ompl.Cost` and
  `ompl.PlannerTerminationCondition` are aliases of the corresponding
  `ompl.base` entries.

### `ompl.plugin` is minimal

There is no C++ plugin anymore. `ompl.plugin` is only a small compatibility
table for scripts that used it for version/logging/kind queries:

```lua
ompl.plugin.getOMPLVersion()   -- returns ompl.version (e.g. '2.0.3')
ompl.plugin.setLogLevel(level) -- same as ompl.setLogLevel
ompl.plugin.getLogLevel()      -- same as ompl.getLogLevel
ompl.plugin.LogLevel           -- same as ompl.LogLevel
ompl.plugin.StateSpaceKind     -- same as ompl.StateSpaceKind
```

`ompl.version`, `ompl.LogLevel` (`DEV2`, `DEV1`, `DEBUG`, `INFO`, `WARN`,
`ERROR`, `NONE`), `ompl.setLogLevel` and `ompl.getLogLevel` come from
ompl-lua. For example, use `ompl.setLogLevel(ompl.LogLevel.WARN)` or
`ompl.plugin.setLogLevel(ompl.plugin.LogLevel.WARN)`.

## Removed API and migration

The following are **not** supported anymore:

- **No C++ plugin, library or handle API.** There is no
  `libsimOMPL-2.dylib`/`.so`/`.dll`, no `loadPlugin 'simOMPL-2'`, no opaque
  handles and no low-level `simOMPL.*` plugin functions. `ompl.plugin` only
  provides the minimal table shown above.
- **No valid-state-sampler allocator callbacks.**
  `SpaceInformation:setValidStateSamplerCallbacks` does not exist. The shim
  does not expose a way to install a custom sampler into a planner;
  `ob.ValidStateSampler(si, sampleFn, sampleNearFn)` and
  `ob.UniformValidStateSampler(si)` can only be used directly for your own
  sampling code. `SpaceInformation:allocValidStateSampler` allocates OMPL's
  default sampler.
- **No old callback-based plugin scenes.** Old `.ttt` scenes and scripts that
  used the removed task/plugin callbacks, handles or old test scenes must be
  ported to the object-oriented API described here. The old test `.ttt`
  scenes are gone; the new tests are Lua scripts in `tests/lua/`.
- **No generated stubs, typecheck file or API documentation.** CMake installs
  only the Lua module files listed above. There is no generated manual page
  for `simOMPL-2`.
- **No C++ execution of collision or dummy-goal checks.** Both run in Lua
  through `sim-2`; see [Performance notes](#performance-notes).

The old task-centric functions map to the new API as follows:

| Old API | New API |
|---|---|
| `createTask` / `destroyTask` | `ob.ProblemDefinition` / `og.SimpleSetup` (no task handle) |
| `createStateSpace`, `destroyStateSpace`, `setDubinsParams` | concrete `ob.*StateSpace` classes or `osim.*StateSpace` constructors |
| `setStateSpace` | `CompoundStateSpace:addSubspace` or `osim.StateSpaceForJoints` |
| `setAlgorithm` | instantiate a planner class and call `setPlanner` / `setProblemDefinition` |
| `setCollisionPairs` | `osim.StateValidityChecker(si, flatPairs)` |
| `setStartState`, `setGoalState`, `addGoalState` | `ProblemDefinition:addStartState`, `setStartAndGoalStates`, `setGoalState`, `GoalStates:addState` |
| `setGoal` (dummy pair) | `osim.DummyPairGoal` |
| `setGoalCallback` | `ob.CallbackGoal` or `ob.Goal(si, fn)` |
| `setStateValidationCallback` | `osim.StateValidityChecker` or `si:setStateValidityChecker(fn)` |
| `setProjectionEvaluationCallback` | `ob.ProjectionEvaluator(space, dim, fn)` + `space:registerDefaultProjection` |
| `setValidStateSamplerCallback` | not supported for planning; `ob.ValidStateSampler` is only for direct sampling |
| `setup` | `SpaceInformation:setup` / `SimpleSetup:setup` |
| `solve` | `Planner:solve` / `SimpleSetup:solve` (returns `solved, status`) |
| `simplifyPath`, `interpolatePath` | `PathSimplifier:simplifyPath`, `PathGeometric:interpolate` |
| `getPath`, `getPathState*`, `getProjectedPathLength`, `getReversedPath` | `ProblemDefinition:getSolutionPath`, `PathGeometric` methods, `osim.getPathStateCount`/`getPathState`, `osim.projectedPathLength`/`getProjectedPathLength`, `osim.getReversedPath` |
| `getPlannerData` | `Planner:getPlannerData` / `SimpleSetup:getPlannerData` (`ob.PlannerData`) |
| `compute` | `SimpleSetup:solve` + `simplifySolution` + `PathGeometric:interpolate` + `getSolutionPath` |
| `readState`, `writeState` | `space:readState`/`writeState` or `osim.readState`/`osim.writeState`; `space:readState(object)` reads another object |
| `isStateValid`, `isStateWithinBounds`, `enforceBounds`, `stateDistance` | `SpaceInformation:isValid`, `StateSpace:isStateWithinBounds`/`satisfiesBounds`, `enforceBounds`, `StateSpace:distance` |
| `projectStates` | `ProjectionEvaluator:project` or the drawing helpers |
| `drawPath`, `drawPlannerData`, `removeDrawingObjects` | `osim.drawPath`, `osim.drawPlannerData`, `osim.removeDrawingObjects` (alias of `osim.removeMarkers`) |
| `setVerboseLevel` | `ompl.setLogLevel(ompl.LogLevel.*)` or `ompl.plugin.setLogLevel(ompl.plugin.LogLevel.*)` |

## Conventions and caveats

### Indices

- OMPL-style APIs are **zero-based**: `PathGeometric:getState(i)` /
  `setState(i, ...)` / `getClosestIndex`, `PlannerData:getVertex(i)` /
  `getEdges(i)` / `addVertex(...)` return indices, `GoalStates:getState(i)` /
  `getStateAt(i)`, `StateSpace:getSubspace(i)` / `getSubspaceWeight(i)`,
  `ProblemDefinition:getStartState(i)` / `hasStartState` return index, and
  `osim.getPathState(path, i)`.
- Lua arrays/tables are **one-based**: state real vectors from
  `State:getReals()` (`r[1]` is the first coordinate), state tables passed to
  `readState`/`writeState`/`ob.State(space, {...})`, `PathGeometric:getStates()`
  results, `GoalStates` state lists for `osim.setGoalStates`, collision-pair
  lists, and the `DummyPairGoal` metric `{x, y, z, angle}`.
- `GoalStates:getStateCount()`, `PathGeometric:getStateCount()`,
  `PlannerData:numVertices()`, `StateSpace:getSubspaceCount()` return counts;
  the last valid index is `count - 1`.

### Sampleable-goal planners

Some planners require a goal with a sampleable region. simOMPL-2 validates a
fixed list and raises a descriptive error at solve time:

`ABITstar`, `AITstar`, `AORRTC`, `AOXRRTConnect`, `ATRRT`, `BFMT`, `BiEST`,
`BiRLRT`, `BITstar`, `BiTRRT`, `BKPIECE1`, `BLITstar`, `EIRMstar`, `EITstar`,
`EST`, `FMT`, `LazyLBTRRT`, `LazyPRM`, `LazyPRMstar`, `LBKPIECE1`, `PRM`,
`PRMstar`, `ProjEST`, `RRTConnect`, `SBL`, `SPARS`, `SPARStwo`, `STRRTstar`,
`TRRTstar`.

- Sampleable goals: `GoalState` (e.g. from `setStartAndGoalStates` or
  `setGoalState`), `GoalStates`, and `GoalSampleableRegion`.
- Non-sampleable goals (use with any-goal planners): `DummyPairGoal`,
  `ob.Goal`, `ob.CallbackGoal`, `ob.GoalRegion`.
- Any-goal planners include `RRT`, `RRTstar`, `RRTsharp`, `RRTXstatic`,
  `InformedRRTstar`, `KPIECE1`, `STRIDE`, `PDST`, `SST`, `LazyRRT`, `RLRT`,
  `LBTRRT`, `TRRT`, `CForest`, `AnytimePathShortening` and others. For a
  dummy-pair goal, use one of these.
- When no planner is set, `SimpleSetup:setup()` asks OMPL's
  `tools::SelfConfig::getDefaultPlanner`. In OMPL 2.0.3 that chooses:
  - `LBKPIECE1` when the goal is sampleable, interpolation is symmetric and a
    default projection exists;
  - `RRTConnect` when the goal is sampleable and interpolation is symmetric
    but there is no default projection;
  - `KPIECE1` otherwise when a default projection exists;
  - `RRT` otherwise.

  Bound state spaces install default projections, so a `SimpleSetup` with a
  bound space will typically get `LBKPIECE1` (sampleable goal) or `KPIECE1`
  (any-goal goal) rather than `RRT`/`RRTConnect`. Call `ss:setPlanner(...)`
  when you need a specific planner.
- `STRRTstar` additionally requires a `SpaceTimeStateSpace` (and a suitable
  motion validator); it is not usable with a plain bound pose/joint space.

### Multithreaded planners and Lua callbacks

`CForest` and `AnytimePathShortening` (and any planner that uses worker
threads) can invoke callbacks from threads other than the main Lua thread.
CoppeliaSim Lua callbacks and `sim-2` scene access are not generally
thread-safe. Avoid multithreaded planners in scripts that use Lua callbacks,
`osim.StateValidityChecker`, `osim.DummyPairGoal` or simulation-bound
projections; prefer single-threaded planners for bound spaces.

### Other semantics

- Callbacks receive a borrowed `ob.State` valid only for the duration of the
  callback. Read values immediately with `state:getReals()` or call
  `state:copy()` if you need to keep the state. Do not return the borrowed
  argument from a sampling callback; return a table or a newly created state.
- **Embedded scripts, stepping and coroutine yields:** OMPL invokes Lua
  callbacks from C++. While the simulation is running, some sim-2 operations
  can trigger automatic thread switching; switching from inside a Lua callback
  invoked by C++ raises `attempt to yield across a C-call boundary`. simOMPL-2
  handles this automatically: every callback-invoking OMPL method
  (`Planner:solve`, `SimpleSetup` solve/simplify, `PathSimplifier` methods,
  `SpaceInformation:isValid` / `checkMotion`,
  `MotionValidator:checkMotion`, `Goal:isSatisfied` / `distanceGoal`,
  `ProjectionEvaluator:project`,
  `StateValidityChecker:isValid` / `clearance`, `PathGeometric:check` /
  `checkAndRepair` / `clearance`, and valid-state sampler `sample` /
  `sampleNear`; `SimpleSetup:setup` also keeps stepping protection), plus
  every `ompl.sim` helper and state read/write, runs with the current script
  temporarily in stepping mode
  (`sim.self:setStepping(true)` ... `setStepping(false)`). The stepping level
  is cumulative: if stepping was already enabled it is left untouched, and
  otherwise it is restored even when a callback raises an error.
  `setYieldAllowed` is not used or required. Scripts therefore do not need
  manual stepping, `ompl.withStepping`, or `setYieldAllowed` handling.
- **No pose flicker between calls:** a guarded OMPL call snapshots the bound
  state space's scene state (object poses and joint values) before invoking
  OMPL and restores it while still in stepping mode. Validity/goal/projection
  callbacks may move the robot to evaluate states, but an automatic thread
  switch after the call can never display the last sampled pose. Explicit
  state writes (`space:writeState`, `osim.writeState`) are not rolled back,
  and drawing helpers only create/remove their own markers. A script-level
  `ompl.withStepping(function() ... end)` block remains available for custom
  code that moves the scene outside the wrapped API; it is optional.
- If you add a custom C++ binding that invokes Lua callbacks, guard it the
  same way (stepping mode plus scene restoration where appropriate).
- `PathSimplifier` methods that assume a metric (`smoothBSpline`, shortcuts,
  etc.) should not be used with non-metric spaces such as asymmetric
  `DubinsStateSpace`.
- `ProblemDefinition:getSolutionPath()` throws if there is no solution;
  check `pd:hasSolution()` or the `solved` return value first.
- A `GoalState` used with a strict planner must have its state set;
  `GoalStates` must contain at least one state. The compatibility layer checks
  this before planning.
- `ProblemDefinition:getStartState(index)`/`hasStartState` rely on the
  Lua-side start copies kept for starts added through the wrapped
  `ProblemDefinition` methods. Start states added by other means may not be
  visible to those two helpers (use `getStartStateCount()` for the OMPL count).
- `STRRTstar`/space-time planning requires `SpaceTimeStateSpace` and a motion
  validator that enforces forward time; see the ompl-lua README for a full
  example. Bound state spaces do not model time and are not intended for
  ST-RRT*.
- `SimpleSetup:setup()` (called internally by `SimpleSetup:solve` after the
  compatibility layer has validated the goal) sets up the space information
  and planner, and picks a default planner from the goal when none is set.
  Set a goal before calling `SimpleSetup:solve`; the goal setters listed in
  [Compatibility behavior](#compatibility-behavior) refresh the automatic
  projection when switching between dummy-pair and regular goals.

## Performance notes

- OMPL's sampling, tree/graph bookkeeping and search run in the compiled
  ompl-lua module. For **simulation-bound** planning, however, every state
  validity check and dummy-goal distance evaluation runs in Lua through the
  `sim-2` API. Projections are evaluated in Lua as well: simulation-based
  projections slice the state's real vector, while dummy-pair projections
  apply the state through `sim-2`. There is no C++ collision checker or C++
  dummy goal anymore.
- Each `osim.StateValidityChecker:isValid` evaluation:
  1. saves the current bound state and the relative poses of object-bound
     components,
  2. writes the candidate state to the bound objects/joints,
  3. runs `checkCollision` for each pair,
  4. restores the saved state/poses.
- Each `DummyPairGoal` distance evaluation temporarily writes the candidate
  state to the scene, reads both dummy poses (and quaternions if the angle
  weight is nonzero), then restores the scene. A dummy-pair projection used
  by planners that require a projection also applies and restores the scene
  for each evaluation; a simulation projection only slices the state reals.
- Practical consequences:
  - Prefer simple collision geometry and as few collision pairs as possible;
    avoid objects that need not participate in collision checking.
  - For simple geometric validity rules that do not need scene collision,
    use a plain Lua `si:setStateValidityChecker(function(state) ... end)`
    instead of applying states to the scene.
  - Keep time budgets modest and pass an explicit budget to `solve` (the
    default is 1.0 s). A 5 s bound planning run can involve thousands of Lua
    scene writes/collision checks.
  - Tune the OMPL state validity checking resolution
    (`si:setStateValidityCheckingResolution`) to trade motion-checking
    fidelity against the number of validity callbacks.
  - Reuse state objects when calling the API directly in loops: create one
    with `space:readState()` / `space:allocState()` and pass it to
    `space:readState(state)`, `space:writeState(state)`, `si:isValid(state)`
    etc. Raw tables are accepted but allocate/convert a state per call.
  - Drawing markers are scene objects; create them after planning and remove
    them when no longer needed.

## Examples

- [examples/holonomicPathPlanning3dof.lua](examples/holonomicPathPlanning3dof.lua)
  ports the embedded script of
  `scenes/pathPlanning/holonomicPathPlanning3dof.ttt` to simOMPL-2. It shows
  a bound `Pose2DStateSpace`, `RRTConnect`, a fast scene-specific validity
  callback using `sim-2`'s no-argument `checkCollision()` (the equivalent of
  the old `sim.handle_all` check), path simplification/interpolation, marker
  drawing and path replay. Planning, simplification, pose restoration and
  marker creation are handled automatically in stepping mode; no manual
  stepping or `withStepping` block is needed. Paste it into the scene's
  `Script` object to replace the old `simOMPL` script.
- [examples/holonomicPathPlanning6dof.lua](examples/holonomicPathPlanning6dof.lua)
  ports the embedded script of
  `scenes/pathPlanning/holonomicPathPlanning6dof.ttt`. It uses a bound
  `Pose3DStateSpace`, `RRTConnect`, the same fast validity callback,
  simplification/interpolation, automatic stepping/scene restoration and
  stop-aware replay.
- [examples/mobileRobotPathPlanning.lua](examples/mobileRobotPathPlanning.lua)
  ports the embedded script of
  `scenes/pathPlanning/mobileRobotPathPlanning.ttt`. It shows a world-frame
  `Position2DStateSpace` bound to the robot's collision volume, a repeated
  time-budgeted `BiTRRT` search, a fast collision-pair validity callback
  against a scene collection, `PathSimplifier` on the solution, planner-data
  and path markers, and continuous replanning while the wheels track the path
  via `sim.Path`. The script runs its own stepping-mode control loop and
  advances the simulation explicitly with `sim.self:step()`; simOMPL-2
  preserves that stepping level and restores the bound collision volume after
  each OMPL call, so the validity callback can use the fast
  `collVolume.worldPosition = ...; collVolume:checkCollision(...)` pattern
  from the old scene script.
- [examples/nonHolonomicPathPlanning.lua](examples/nonHolonomicPathPlanning.lua)
  ports the embedded script of
  `scenes/pathPlanning/nonHolonomicPathPlanning.ttt`. It shows a `DubinsStateSpace`
  bound to `/StartConfiguration` (turning radius `0.05`, with the
  forward/backward checkbox selecting the symmetric mode), an `RRT` search,
  `simplifyMax` followed by interpolation to 150 states (the old
  `simOMPL.compute(task, 10, -1, 150)` sequence), validation against the
  `Car` shape and all collidable objects, a line marker for the path, and a
  `simUI` dialog whose Search/Follow buttons plan and replay the path. The
  follow loop matches the original script, returning the car to the first
  path state at the end. The dialog requires the CoppeliaSim GUI (`simUI`);
  the planning and follow logic can be exercised headlessly with a simUI
  stub.
- [examples/roadmapMultiquery.lua](examples/roadmapMultiquery.lua)
  ports the embedded script of
  `scenes/pathPlanning/roadmapMultiquery.ttt`. It shows a multi-query `PRM`
  roadmap built once (`planner:setup()`), then queried alternately from
  `/start` and `/start2` to `/goal` by calling `planner:clearQuery()`,
  `pd:clearSolutionPaths()`, `pd:clearStartStates()` and adding the new
  start state before each `solve(4)`. Each solution is simplified for one
  second, interpolated to 100 states, drawn with `osim.drawPath`, and — when
  the simUI "Display roadmap" checkbox is checked — the roadmap is drawn
  with `osim.drawPlannerData`. `/obj` is then moved through 2001 samples of
  the path (the old `sim.getPathLengths`/`getPathInterpolatedConfig` loop,
  expressed with OMPL path arc lengths and state interpolation), after which
  the markers are removed.
- [examples/simpleManipulatorPathPlanning.lua](examples/simpleManipulatorPathPlanning.lua)
  ports the embedded script of
  `scenes/pathPlanning/simpleManipulatorPathPlanning.ttt`. The pick/drop, IK
  (`simIK-2`), trajectory generation and gripper logic are taken verbatim from
  the scene script; only the joint-space path planning uses simOMPL-2. Its
  `findPath` builds `osim.StateSpaceForJoints` for the six manipulator joints,
  checks the robot collection against all collidable objects and against
  itself, and tries `RRTstar` followed by two `RRTConnect` fallbacks, requiring
  an exact solution (`PlannerStatus:isExact()`) before simplifying the
  solution and returning flat six-value joint states for `followPath`.
  Headless runs of the ported `findPath` in the scene found exact paths to
  valid goal configurations and restored the home configuration afterwards.
- [examples/stateValidationCallback.lua](examples/stateValidationCallback.lua)
  ports the embedded script of
  `scenes/pathPlanning/stateValidationCallback-lua.ttt`. Instead of collision
  pairs it installs a custom state validity callback that checks whether the
  distance between the robot's `start` shape and the rest of the scene is
  between `minDistance` (`0.01`) and `maxDistance` (`0.05`), drawing the
  nearest-point segment for every valid state in red. The callback saves the
  bound state with `space:readState()`, applies the candidate with
  `space:writeState()`, and restores the saved state (the old
  `simOMPL.readState`/`writeState(task, ...)` calls). Planning uses
  `RRTConnect`; the solution is simplified with `simplifyMax` and interpolated
  to 800 states, drawn as a path marker, and followed with a `sim.Path`
  (`types = {'lin','lin','ang'}`) in 401 simulation steps. The embedded run
  reached the goal through the maze with both markers present and no yield
  errors.
- [examples/stateValidityCheckingResolution.lua](examples/stateValidityCheckingResolution.lua)
  ports the embedded script of
  `scenes/pathPlanning/stateValidityCheckingResolution.ttt`. A `simUI`
  hslider (10…35, initial 15) sets the state-validity checking resolution to
  `10^(-value/10)` and updates the label. `RRTConnect` plans a position3d path
  for `/Obj`; the custom validity callback applies each candidate with the
  bound space, checks `/Obj` against `/Wall` and `/Floor`, and logs every
  checked state as a red (collision) or green (free) overlay `points` marker
  item. The solution is simplified with `simplifyMax`, interpolated to 150
  states, drawn with `osim.drawPath`, and replayed on `/Obj` continuously.
  The simUI dialog requires the GUI; the headless check used a simUI stub and
  verified the resolution/label, marker counts, 150-state path and final
  object pose.

## Tests

A headless Lua test suite is included. It requires a built/installed
CoppeliaSim macOS app bundle with the ompl-lua rock in its LuaRocks tree and
the path-planning scenes from `devel/Source/scenes/pathPlanning`:

```sh
# From the simOMPL-2 source checkout
./tests/run_tests.sh
```

The runner:

- auto-selects an app under
  `../../../Output/CoppeliaSim_*_macOS*/coppeliaSim.app` (relative to the
  simOMPL-2 checkout, i.e. `devel/Output/...`) that has
  `Contents/MacOS/coppeliaSim`, `Contents/MacOS/libcoppeliaSimHeadless.dylib`
  and `Contents/Resources/luarocks/share/lua/5.4/ompl.lua`;
- accepts `COPPELIASIM_APP_ROOT` to choose the app explicitly. It may be the
  directory containing `coppeliaSim.app` or a path to `coppeliaSim.app`
  itself.
- uses `SIMOMPL_SCENES_DIR` (default `../../../Source/scenes/pathPlanning`) as
  the scene directory for the scene-based tests;
- runs each test with `coppeliaSim --true-headless --verbosity=warnings
  --cmd`, a temporary `HOME`/`TMPDIR`, `COPPELIASIM_USER_SETTINGS_FOLDER_SUFFIX=_test`
  and a 120 s timeout per test;
- runs the tests from the source tree by default (it prepends `lua/?.lua` and
  `lua/?/init.lua` to `package.path`), or from the **installed copy** in the
  app tree when `SIMOMPL_TEST_FROM_APP=1` is set. Installed-copy mode requires
  install simOMPL-2 into the app first (see above) and does not prepend the
  source path.

Examples:

```sh
# Explicitly select the Lite app bundle (auto-detection normally finds it)
COPPELIASIM_APP_ROOT="$PWD/../../../Output/CoppeliaSim_Lite_V4_11_0_rev2_macOS27_arm64" \
  ./tests/run_tests.sh

# Verify the installed copy in the app tree
SIMOMPL_TEST_FROM_APP=1 \
COPPELIASIM_APP_ROOT="$PWD/../../../Output/CoppeliaSim_Lite_V4_11_0_rev2_macOS27_arm64" \
  ./tests/run_tests.sh
```

The runner exits with `0` when all tests pass, `1` when a test fails and `2`
for setup problems (app bundle, executable, scene directory or ompl rock not
found). The test runner currently assumes the macOS app-bundle layout.

| Test | Coverage |
|---|---|
| `test_base.lua` | ompl-lua base surface through the shim: bounds, state spaces, states, goals, objectives, samplers, `ProblemDefinition`, planners, paths, simplifier, planner data, `SimpleSetup`; verifies `solve` returns `solved, status` and that `RRTConnect` rejects a non-sampleable goal. |
| `test_geometric.lua` | Projection evaluators, path operations, simplifier, planner catalog, parameters, `SimpleSetup` default planner and allocator, `GoalStates` with multiple starts. |
| `test_callbacks.lua` | Callback validity checkers and `GoalSampleableRegion`, PRM with a sampleable callback goal. |
| `test_termination.lua` | `PlannerTerminationCondition` factories, `orWith`/`andWith`, planner and `SimpleSetup` solves with timed conditions, simplifier with a PTC. |
| `test_sim_spaces.lua` | Bound `Position2D`/`Position3D`/`Pose3D`/`Dubins` spaces, `readState`/`writeState` overloads including reading another object, projections and state I/O through `sim-2`. |
| `test_sim_collision.lua` | Loads `mobileRobotPathPlanning.ttt`; `Pose2DStateSpace`, collision-pair validity checker with scene restore, `DummyPairGoal` with RRT, marker drawing, projected path length, reversed path and path/goal helpers. |
| `test_sim_joints.lua` | Loads `simpleManipulatorPathPlanning.ttt`; joint and cyclic-joint spaces, `StateSpaceForJoint` auto-detection, default component weights, compound `StateSpaceForJoints`, state I/O and projection. |

The scene-based tests require the path-planning scenes; do not run them
without a working app bundle and the ompl-lua rock.

## License

See [`license.txt`](license.txt). ompl-lua and OMPL have their own licenses;
see the ompl-lua project.
