-- CoppeliaSim-specific extension namespace for the pure-Lua simOMPL-2 shim.
--
--     local ompl = require 'simOMPL-2'
--     local ob, og = ompl.base, ompl.geometric
--     local osim = ompl.sim

local util = require 'simOMPL-2.util'
local compat = require 'simOMPL-2.compat'
local StateSpace = require 'simOMPL-2.sim.StateSpace'
local Goal = require 'simOMPL-2.sim.Goal'
local Validity = require 'simOMPL-2.sim.StateValidityChecker'
local Drawing = require 'simOMPL-2.sim.Drawing'

local sim = {}

local function copy(dst, src, names)
    if names then
        for _, name in ipairs(names) do dst[name] = src[name] end
    else
        for k, v in pairs(src) do dst[k] = v end
    end
end

copy(sim, StateSpace, {
    'Pose2DStateSpace', 'Position2DStateSpace', 'Position3DStateSpace',
    'Pose3DStateSpace', 'JointStateSpace', 'CyclicJointStateSpace',
    'DubinsStateSpace', 'StateSpaceForJoint', 'StateSpaceForJoints',
    'readState', 'writeState', 'getKind', 'hasBinding',
})
copy(sim, Goal)
copy(sim, Validity, { 'StateValidityChecker' })
copy(sim, Drawing)

sim.StateSpaceKind = util.StateSpaceKind

-- Historical aliases.
sim.setStateSpaceForJoints = sim.StateSpaceForJoints
sim.createStateSpaceForJoint = sim.StateSpaceForJoint
sim.removeDrawingObjects = sim.removeMarkers

-- @fun {lua_only=true} setGoalStates clear a GoalStates object and add several states
-- @arg table goal an ob.Goal object
-- @arg table states list of states or vectors
function sim.setGoalStates(goal, states)
    goal:clear()
    for i = 1, #states do goal:addState(states[i]) end
    return goal
end

function sim.getPathStateCount(path) return path:getStateCount() end
function sim.getPathState(path, index) return path:getState(index) end

-- Every helper exposed here can read or write the scene (state I/O,
-- collision checks, projections, marker creation/removal), so keep automatic
-- thread switching disabled for the duration of each call.  Scripts using
-- simOMPL-2 therefore never have to manage stepping themselves.
if compat.withStepping then
    for name, value in pairs(sim) do
        if type(value) == 'function' then
            sim[name] = function(...) return compat.withStepping(value, ...) end
        end
    end
end

return sim
