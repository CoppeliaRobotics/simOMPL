-- CoppeliaSim dummy-pair goal for the pure-Lua simOMPL-2 shim.
--
-- The goal is a regular ompl-lua callback Goal; its distance is computed in
-- Lua from the current positions/orientations of two scene dummies after
-- applying the candidate state to the bound robot objects.

local ompl = require 'ompl'
local ob = ompl.base
local util = require 'simOMPL-2.util'
local compat = require 'simOMPL-2.compat'
local StateSpace = require 'simOMPL-2.sim.StateSpace'

local M = {}

local goalIdx = compat.indexes and compat.indexes.goal
if not goalIdx then
    local probeSI = ob.SpaceInformation(ob.RealVectorStateSpace(1))
    local probeGoal = ob.Goal(probeSI, function() return false, 0 end)
    goalIdx = util.methods(probeGoal)
end

local function dummyPosition(handle, refHandle)
    local obj = util.simObject(handle, 'dummy')
    local opts = StateSpace.poseOptions(refHandle)
    local p = opts and obj:getPosition(opts) or obj:getPosition()
    return p:data()
end

local function dummyQuaternion(handle, refHandle)
    local obj = util.simObject(handle, 'dummy')
    local opts = StateSpace.poseOptions(refHandle)
    local q = opts and obj:getQuaternion(opts) or obj:getQuaternion()
    return q:data()
end

local function clamp(v, lo, hi)
    if v < lo then return lo end
    if v > hi then return hi end
    return v
end

local function computeDistance(meta, state)
    return StateSpace.withAppliedState(meta.space, state, function()
        local pGoal = dummyPosition(meta.goalDummy, meta.refDummy)
        local pRobot = dummyPosition(meta.robotDummy, meta.refDummy)
        local m = meta.metric
        local dx = (pGoal[1] - pRobot[1]) * m[1]
        local dy = (pGoal[2] - pRobot[2]) * m[2]
        local dz = (pGoal[3] - pRobot[3]) * m[3]
        local d = math.sqrt(dx * dx + dy * dy + dz * dz)
        if m[4] ~= 0 then
            local qGoal = dummyQuaternion(meta.goalDummy, meta.refDummy)
            local qRobot = dummyQuaternion(meta.robotDummy, meta.refDummy)
            local dot = qGoal[1] * qRobot[1] + qGoal[2] * qRobot[2] +
                        qGoal[3] * qRobot[3] + qGoal[4] * qRobot[4]
            local angle = 2 * math.acos(clamp(math.abs(dot), 0, 1))
            d = math.sqrt(d * d + (angle * m[4]) ^ 2)
        end
        return d
    end)
end

-- @fun {lua_only=true} DummyPairGoal create a goal based on matching two simulator dummies
-- @arg table si an ob.SpaceInformation object
-- @arg handle robotDummyHandle dummy attached to the robot (handle or sim-2 object)
-- @arg handle goalDummyHandle fixed dummy representing the goal (handle or sim-2 object)
-- @arg {type='double',default=0.001} tolerance allowed distance to the goal
-- @arg {type='double[4]',default={1,1,1,0.1}} metric x, y, z, angle weights
-- @arg {type='handle',default=-1} refDummyHandle optional reference dummy (handle or sim-2 object)
-- @ret table goal the new ompl.base.Goal
function M.DummyPairGoal(si, robotDummyHandle, goalDummyHandle, tolerance, metric, refDummyHandle)
    assert(type(si) == 'userdata', 'DummyPairGoal: expected a SpaceInformation')
    local space = si:getStateSpace()
    if not StateSpace.hasBinding(space) then
        error('dummy-pair goal requires a simulation-bound state space', 2)
    end
    local ref = -1
    if refDummyHandle ~= nil and refDummyHandle ~= -1 then
        ref = util.objectHandle(refDummyHandle, 'reference dummy')
    end
    local meta = {
        si = si,
        space = space,
        robotDummy = util.objectHandle(robotDummyHandle, 'robot dummy'),
        goalDummy = util.objectHandle(goalDummyHandle, 'goal dummy'),
        refDummy = ref,
        tolerance = tolerance or 0.001,
        metric = util.numbers(metric or {1, 1, 1, 0.1}, 4, 'goal metric'),
    }
    local goal = ob.Goal(si, function(state)
        local d = computeDistance(meta, state)
        return d <= meta.tolerance, d
    end)
    util.registerGoal(goal, meta)
    return goal
end

-- ---------------------------------------------------------------------------
-- Compatibility methods on Goal userdata
-- ---------------------------------------------------------------------------
if not util.__simGoalMethodsInstalled then
    util.__simGoalMethodsInstalled = true
    local function metaFor(goal)
        local meta = util.getGoalMeta(goal)
        if not meta then error('goal is not a DummyPairGoal', 3) end
        return meta
    end

    goalIdx.getTolerance = function(self)
        return metaFor(self).tolerance
    end

    goalIdx.setTolerance = function(self, tolerance)
        assert(type(tolerance) == 'number', 'tolerance must be a number')
        metaFor(self).tolerance = tolerance
        return self
    end

    goalIdx.getMetric = function(self)
        local m = metaFor(self).metric
        return {m[1], m[2], m[3], m[4]}
    end

    goalIdx.setMetric = function(self, metric)
        metaFor(self).metric = util.numbers(metric, 4, 'goal metric')
        return self
    end
end

return M
