-- CoppeliaSim-bound state spaces for the pure-Lua simOMPL-2 shim.
--
-- Each bound space is a regular ompl-lua state space (SE2/SE3/RealVector/SO2/
-- Dubins) with binding metadata attached in a side registry.  State I/O and
-- collision checking are implemented in Lua through the sim-2 API; no C++
-- plugin code is involved.

local ompl = require 'ompl'
local ob = ompl.base
local util = require('simOMPL-2.util')
local compat = require('simOMPL-2.compat')

local K = util.StateSpaceKind
local M = {}

local INDEX = compat.indexes or {}
local spaceIdx = INDEX.space
if not spaceIdx then
    local probe = ob.SE2StateSpace()
    spaceIdx = util.methods(probe)
end

local BINDING_DIM = {
    position2d = 2,
    pose2d = 2,
    dubins = 2,
    position3d = 3,
    pose3d = 3,
    joint = 1,
    cyclic = 1,
}

local KIND_BINDING = {
    [K.SimPosition2D] = 'position2d',
    [K.SimPosition3D] = 'position3d',
    [K.SimPose2D] = 'pose2d',
    [K.SimPose3D] = 'pose3d',
    [K.SimJoint] = 'joint',
    [K.SimCyclicJoint] = 'cyclic',
    [K.SimDubins] = 'dubins',
}

local EXPECTED_BOUNDS = {
    position2d = 2,
    pose2d = 2,
    dubins = 2,
    position3d = 3,
    pose3d = 3,
    joint = 1,
    cyclic = 0,
}

local function poseOptions(refHandle)
    if refHandle ~= nil and refHandle >= 0 then
        return {relativeToObject = util.simObject(refHandle, 'reference object')}
    end
    return nil
end

local function getPosition(obj, opts)
    local p = opts and obj:getPosition(opts) or obj:getPosition()
    return p:data()
end

local function getQuaternion(obj, opts)
    local q = opts and obj:getQuaternion(opts) or obj:getQuaternion()
    return q:data()
end

local function clamp(v, lo, hi)
    if v < lo then return lo end
    if v > hi then return hi end
    return v
end

-- ZYX Euler angles (roll, pitch, yaw) <-> quaternion {x, y, z, w}.
local function quaternionToEuler(x, y, z, w)
    local sinp = clamp(2 * (w * y - z * x), -1, 1)
    local pitch = math.asin(sinp)
    local roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    local yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw
end

local function eulerToQuaternion(roll, pitch, yaw)
    local cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    local cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    local cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return {
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    }
end

-- ---------------------------------------------------------------------------
-- Real-value slicing / leaf discovery
-- ---------------------------------------------------------------------------
local realCountCache = {}

local function realCount(space)
    for i = #realCountCache, 1, -1 do
        if realCountCache[i].space == space then return realCountCache[i].count end
    end
    local state = space:allocState()
    local count = #state:getReals()
    realCountCache[#realCountCache + 1] = {space = space, count = count}
    return count
end

-- Returns an ordered list of simulator-bound leaves with their offset in the
-- root state's real vector.
function M.collectLeaves(space)
    local leaves = {}
    local function walk(current, offset)
        local meta = util.getSpaceMeta(current)
        if meta and meta.binding then
            leaves[#leaves + 1] = {
                space = current,
                binding = meta.binding,
                kind = meta.kind,
                offset = offset,
                length = realCount(current),
                weight = meta.weight,
            }
            return
        end
        if current:isCompound() then
            local pos = offset
            for i = 0, current:getSubspaceCount() - 1 do
                local child = current:getSubspace(i)
                walk(child, pos)
                pos = pos + realCount(child)
            end
        end
    end
    walk(space, 0)
    return leaves
end

function M.hasBinding(space)
    return #M.collectLeaves(space) > 0
end

function M.getBindingCount(space)
    return #M.collectLeaves(space)
end

-- ---------------------------------------------------------------------------
-- Reading/writing states from/to the scene
-- ---------------------------------------------------------------------------
local function readLeaf(leaf, objectHandle)
    local binding = leaf.binding
    local obj = util.simObject(objectHandle, 'object or joint')
    local opts = poseOptions(binding.ref)
    local kind = binding.type
    if kind == 'pose2d' or kind == 'dubins' then
        local p = getPosition(obj, opts)
        local q = getQuaternion(obj, opts)
        local _, _, yaw = quaternionToEuler(q[1], q[2], q[3], q[4])
        return {p[1], p[2], yaw}
    elseif kind == 'pose3d' then
        local p = getPosition(obj, opts)
        local q = getQuaternion(obj, opts)
        return {p[1], p[2], p[3], q[1], q[2], q[3], q[4]}
    elseif kind == 'position2d' then
        local p = getPosition(obj, opts)
        return {p[1], p[2]}
    elseif kind == 'position3d' then
        local p = getPosition(obj, opts)
        return {p[1], p[2], p[3]}
    elseif kind == 'joint' or kind == 'cyclic' then
        return {obj.joint.position}
    end
    return {}
end

local function writeLeaf(leaf, values)
    local binding = leaf.binding
    local obj = util.simObject(binding.object, 'object or joint')
    local opts = poseOptions(binding.ref)
    local kind = binding.type
    if kind == 'pose2d' or kind == 'dubins' then
        local p = getPosition(obj, opts)
        local q = getQuaternion(obj, opts)
        local roll, pitch = quaternionToEuler(q[1], q[2], q[3], q[4])
        local newQ = eulerToQuaternion(roll, pitch, values[3])
        obj:setQuaternion(newQ, opts)
        obj:setPosition({values[1], values[2], p[3]}, opts)
    elseif kind == 'pose3d' then
        obj:setQuaternion({values[4], values[5], values[6], values[7]}, opts)
        obj:setPosition({values[1], values[2], values[3]}, opts)
    elseif kind == 'position2d' then
        local p = getPosition(obj, opts)
        obj:setPosition({values[1], values[2], p[3]}, opts)
    elseif kind == 'position3d' then
        obj:setPosition({values[1], values[2], values[3]}, opts)
    elseif kind == 'joint' or kind == 'cyclic' then
        obj.joint.position = values[1]
    end
end

local function parseReadArgs(space, a, b)
    local state, object
    if a == nil then
        if b ~= nil then
            if not util.isState(b) then
                error('readState expects a State object or a source object/handle', 3)
            end
            state = b
        end
    elseif util.isState(a) then
        state = a
        if b ~= nil then
            if util.isState(b) then error('readState accepts at most one State object', 3) end
            object = util.objectHandle(b, 'source object')
        end
    else
        object = util.objectHandle(a, 'source object')
        if b ~= nil then
            if not util.isState(b) then
                error('readState expects a State object as its second argument when a source object is given', 3)
            end
            state = b
        end
    end
    if state == nil then state = space:allocState() end
    return state, object
end

-- API-compatible readState variants:
--   readState(space)                 -> new State from bound object
--   readState(space, state)          -> fill existing State
--   readState(space, object)         -> new State from another object
--   readState(space, object, state)  -> fill existing State from another object
--   readState(space, state, object)  -> equivalent
function M.readState(space, a, b)
    local state, object = parseReadArgs(space, a, b)
    local leaves = M.collectLeaves(space)
    if object ~= nil then
        if #leaves == 0 then
            error('state space is not bound to a simulator object', 2)
        elseif #leaves > 1 then
            error('reading from a different object is only supported for state spaces with a single simulator-bound component', 2)
        end
    end
    if #leaves == 0 then return state end
    -- getReals() returns a sol2 vector userdata; copy it to a plain Lua
    -- table before modifying and passing it back to setReals().
    local rawReals = state:getReals()
    local reals = {}
    for i = 1, #rawReals do reals[i] = rawReals[i] end
    for _, leaf in ipairs(leaves) do
        local sourceObject = object or leaf.binding.object
        local values = readLeaf(leaf, sourceObject)
        for i = 1, leaf.length do
            reals[leaf.offset + i] = values[i]
        end
    end
    state:setReals(reals)
    return state
end

function M.writeState(space, stateValue)
    local state = util.toState(space, stateValue)
    local leaves = M.collectLeaves(space)
    if #leaves == 0 then return space end
    local reals = state:getReals()
    for _, leaf in ipairs(leaves) do
        local values = {}
        for i = 1, leaf.length do values[i] = reals[leaf.offset + i] end
        writeLeaf(leaf, values)
    end
    return space
end

-- ---------------------------------------------------------------------------
-- State guard (save/restore scene state around validity/goal/projection calls)
-- ---------------------------------------------------------------------------
local function saveRelPoses(space)
    local poses = {}
    local seen = {}
    for _, leaf in ipairs(M.collectLeaves(space)) do
        local kind = leaf.binding.type
        if kind ~= 'joint' and kind ~= 'cyclic' then
            local handle = leaf.binding.object
            if not seen[handle] then
                seen[handle] = true
                local obj = util.simObject(handle, 'object')
                local parent = obj.parent
                local opts = parent and {relativeToObject = parent} or nil
                poses[#poses + 1] = {
                    obj = obj,
                    opts = opts,
                    position = getPosition(obj, opts),
                    quaternion = getQuaternion(obj, opts),
                }
            end
        end
    end
    return poses
end

local function restoreRelPoses(poses)
    for _, entry in ipairs(poses) do
        entry.obj:setQuaternion(entry.quaternion, entry.opts)
        entry.obj:setPosition(entry.position, entry.opts)
    end
end

function M.newStateGuard(space)
    local oldState = M.readState(space)
    local poses = saveRelPoses(space)
    local restored = false
    return {
        geometry = poses,
        restore = function(self)
            if restored then return end
            restored = true
            M.writeState(space, oldState)
            restoreRelPoses(poses)
        end,
    }
end

-- Perform fn with the given state applied to the scene, always restoring the
-- previous scene state afterwards.
local function withAppliedState(space, stateValue, fn)
    local state = util.toState(space, stateValue)
    local guard = M.newStateGuard(space)
    local ok, result = pcall(function()
        M.writeState(space, state)
        return fn()
    end)
    guard:restore()
    if not ok then error(result, 2) end
    return result
end

-- ---------------------------------------------------------------------------
-- Projection evaluators
-- ---------------------------------------------------------------------------
local rawRegisterDefaultProjection = spaceIdx.registerDefaultProjection

local function projectLeafValues(state, leaf, dim)
    local reals = state:getReals()
    local result = {}
    for i = 1, dim do result[i] = reals[leaf.offset + i] end
    return result
end

local function makeSimProjection(space, forcedLeaf)
    local leaves = M.collectLeaves(space)
    if #leaves == 0 then return nil end
    local selected = forcedLeaf
    if not selected then
        selected = leaves[1]
        for _, leaf in ipairs(leaves) do
            if leaf.binding.useForProjection then
                selected = leaf
                break
            end
        end
    end
    local dim = BINDING_DIM[selected.binding.type] or 1
    local projection = ob.ProjectionEvaluator(space, dim, function(state)
        return projectLeafValues(state, selected, dim)
    end)
    local cells = {}
    for i = 1, dim do cells[i] = 0.05 end
    projection:setCellSizes(cells)
    return projection, selected
end

local function registerSimProjection(space, force)
    local leaves = M.collectLeaves(space)
    if #leaves == 0 then return false end
    local meta = util.getSpaceMeta(space) or {}
    if meta.userProjection and not force then return false end
    local projection = makeSimProjection(space)
    if not projection then return false end
    rawRegisterDefaultProjection(space, projection)
    util.updateSpaceMeta(space, {autoProjection = true, userProjection = false})
    pcall(projection.setup, projection)
    return true
end

local function makeDummyProjection(space, dummyMeta)
    local dim = 0
    for i = 1, 3 do
        if dummyMeta.metric[i] ~= 0 then dim = dim + 1 end
    end
    if dim == 0 then dim = 1 end
    local projection = ob.ProjectionEvaluator(space, dim, function(state)
        local position = withAppliedState(space, state, function()
            local opts = poseOptions(dummyMeta.refDummy)
            local obj = util.simObject(dummyMeta.robotDummy, 'robot dummy')
            return getPosition(obj, opts)
        end)
        local values = {}
        for i = 1, 3 do
            if dummyMeta.metric[i] ~= 0 then
                values[#values + 1] = position[i]
            end
        end
        if #values == 0 then values[1] = 0 end
        return values
    end)
    local cells = {}
    for i = 1, dim do cells[i] = 0.05 end
    projection:setCellSizes(cells)
    return projection
end

-- Called when a ProblemDefinition receives a goal.  The former plugin
-- installed a dummy-goal projection automatically and restored the normal
-- simulation projection when a regular goal was set.
function M.onProblemGoalSet(pdef, goal)
    if not pdef then return end
    local si = pdef:getSpaceInformation()
    if not si then return end
    local space = si:getStateSpace()
    local leaves = M.collectLeaves(space)
    if #leaves == 0 then return end
    local meta = util.getSpaceMeta(space) or {}
    if meta.userProjection then return end
    local dummyMeta = goal and util.getGoalMeta(goal) or nil
    if dummyMeta then
        local projection = makeDummyProjection(space, dummyMeta)
        rawRegisterDefaultProjection(space, projection)
        util.updateSpaceMeta(space, {autoProjection = true, userProjection = false})
        pcall(projection.setup, projection)
    elseif meta.autoProjection then
        registerSimProjection(space, true)
    end
end

-- Expose ProjectionEvaluator:fromSimulation(space) as in the old API.
local function installProjectionHelpers()
    local PE = ob.ProjectionEvaluator
    if type(PE) == 'table' and PE.fromSimulation == nil then
        function PE.fromSimulation(space)
            local projection = makeSimProjection(space)
            if not projection then
                error('state space has no simulation-bound component to project', 2)
            end
            return projection
        end
    end
    -- The compatibility layer does not mark user projections; do it here so
    -- automatic simulation projections never overwrite an explicit one.
    spaceIdx.registerDefaultProjection = function(self, projection)
        util.updateSpaceMeta(self, {userProjection = true, autoProjection = false})
        rawRegisterDefaultProjection(self, projection)
        return self
    end
end

-- ---------------------------------------------------------------------------
-- Bound state-space constructors
-- ---------------------------------------------------------------------------
local function boundsArrays(low, high, expected, what)
    if low == nil then low = {} end
    if high == nil then high = {} end
    if type(low) ~= 'table' or type(high) ~= 'table' then
        error('bounds must be tables (low, high)', 2)
    end
    local l = util.numbers(low, nil, 'boundsLow')
    local h = util.numbers(high, nil, 'boundsHigh')
    if #l ~= #h then error('boundsLow and boundsHigh must have the same length', 2) end
    if expected ~= nil and #l ~= expected then
        error(string.format('%s: expected %d bounds, got %d', what or 'state space', expected, #l), 2)
    end
    return l, h
end

local function resolveJoint(value, what)
    local joint = util.objectHandle(value, 'joint')
    local jointObj = util.simObject(joint, 'joint')
    if jointObj.type ~= 'joint' then
        error((what or 'joint') .. ': object is not a joint', 2)
    end
    return joint, jointObj
end

local function jointBounds(jointObj, what)
    local bounds = jointObj.joint.bounds
    if bounds == nil or bounds[1] == nil or bounds[2] == nil then
        error((what or 'joint') .. ': joint has no lower/upper bounds', 2)
    end
    if type(bounds[1]) ~= 'number' or type(bounds[2]) ~= 'number' then
        error((what or 'joint') .. ': joint bounds must be numbers', 2)
    end
    return {bounds[1]}, {bounds[2]}
end

local function addBinding(space, kind, bindingType, objectHandle, refHandle, useForProjection, weight)
    local meta = util.getSpaceMeta(space) or {}
    meta.kind = kind
    meta.binding = {
        type = bindingType,
        object = objectHandle,
        ref = refHandle or -1,
        useForProjection = useForProjection and true or false,
    }
    meta.weight = weight or 1.0
    util.registerSpace(space, meta)
    return meta
end

local function newBoundSpace(kind, name, objectHandle, low, high, useForProjection, weight, refHandle,
                             dubinsRadius, dubinsSymmetric)
    local bindingType = KIND_BINDING[kind]
    if not bindingType then error('unknown simulation-bound state space kind', 2) end
    local object = util.objectHandle(objectHandle, 'object or joint')
    local ref = -1
    if refHandle ~= nil and refHandle ~= -1 then
        ref = util.objectHandle(refHandle, 'reference object')
    end
    if weight ~= nil and weight <= 0 then
        error('state space component weight must be positive', 2)
    end
    local l, h = boundsArrays(low, high, EXPECTED_BOUNDS[bindingType], name)

    local space
    if bindingType == 'position2d' then
        space = ob.RealVectorStateSpace(2)
    elseif bindingType == 'position3d' then
        space = ob.RealVectorStateSpace(3)
    elseif bindingType == 'pose2d' then
        space = ob.SE2StateSpace()
    elseif bindingType == 'pose3d' then
        space = ob.SE3StateSpace()
    elseif bindingType == 'joint' then
        space = ob.RealVectorStateSpace(1)
    elseif bindingType == 'cyclic' then
        space = ob.SO2StateSpace()
    elseif bindingType == 'dubins' then
        local radius = dubinsRadius or 0.05
        if radius <= 0 then error('Dubins turning radius must be positive', 2) end
        space = ob.DubinsStateSpace(radius, dubinsSymmetric and true or false)
    end

    if name ~= nil and name ~= '' then space:setName(name) end
    if #l > 0 then space:setBounds(l, h) end
    addBinding(space, kind, bindingType, object, ref, useForProjection, weight or 1.0)
    registerSimProjection(space, true)
    return space
end

local function classTable(kind, constructor)
    return setmetatable({__simStateSpaceKind = kind}, {
        __call = function(_, ...) return constructor(...) end,
    })
end

M.Pose2DStateSpace = classTable(K.SimPose2D, function(name, object, low, high, useForProjection, weight, ref)
    return newBoundSpace(K.SimPose2D, name, object, low, high, useForProjection, weight, ref)
end)

M.Position2DStateSpace = classTable(K.SimPosition2D, function(name, object, low, high, useForProjection, weight, ref)
    return newBoundSpace(K.SimPosition2D, name, object, low, high, useForProjection, weight, ref)
end)

M.Position3DStateSpace = classTable(K.SimPosition3D, function(name, object, low, high, useForProjection, weight, ref)
    return newBoundSpace(K.SimPosition3D, name, object, low, high, useForProjection, weight, ref)
end)

M.Pose3DStateSpace = classTable(K.SimPose3D, function(name, object, low, high, useForProjection, weight, ref)
    return newBoundSpace(K.SimPose3D, name, object, low, high, useForProjection, weight, ref)
end)

M.JointStateSpace = classTable(K.SimJoint, function(name, joint, useForProjection, weight)
    if type(useForProjection) == 'table' or type(weight) == 'table' then
        error('JointStateSpace(name, joint, useForProjection, weight): bounds are read from the joint; low/high arguments are not accepted', 2)
    end
    local jointHandle, jointObj = resolveJoint(joint, 'JointStateSpace')
    local low, high = jointBounds(jointObj, 'JointStateSpace')
    return newBoundSpace(K.SimJoint, name, jointHandle, low, high, useForProjection, weight, -1)
end)

M.CyclicJointStateSpace = classTable(K.SimCyclicJoint, function(name, joint, useForProjection, weight)
    return newBoundSpace(K.SimCyclicJoint, name, joint, {}, {}, useForProjection, weight, -1)
end)

M.DubinsStateSpace = classTable(K.SimDubins, function(name, object, low, high, useForProjection, weight, ref,
                                                         radius, symmetric)
    return newBoundSpace(K.SimDubins, name, object, low, high, useForProjection, weight, ref,
        radius or 0.05, symmetric)
end)

function M.StateSpaceForJoint(name, jointHandle, useForProjection, weight)
    local joint, jointObj = resolveJoint(jointHandle, 'StateSpaceForJoint')
    if jointObj.joint.cyclic then
        return M.CyclicJointStateSpace(name, joint, useForProjection, weight)
    end
    return M.JointStateSpace(name, joint, useForProjection, weight)
end

function M.StateSpaceForJoints(jointHandles, useForProjection, weights, names)
    assert(type(jointHandles) == 'table', 'jointHandles must be a table')
    local compound = ob.CompoundStateSpace()
    for i, jointHandle in ipairs(jointHandles) do
        local joint = util.objectHandle(jointHandle, 'joint')
        local jointObj = util.simObject(joint, 'joint')
        local name = names and names[i]
        if not name or name == '' then name = jointObj.name end
        if not name or name == '' then name = 'joint' .. i end
        local use = useForProjection and useForProjection[i] or false
        local weight = weights and weights[i] or 1.0
        local subspace = M.StateSpaceForJoint(name, joint, use, weight)
        compound:addSubspace(subspace, weight)
    end
    registerSimProjection(compound, true)
    return compound
end

-- ---------------------------------------------------------------------------
-- Install StateSpace methods and cross-module hooks
-- ---------------------------------------------------------------------------
local function install()
    if util.__simStateSpaceInstalled then return end
    util.__simStateSpaceInstalled = true

    installProjectionHelpers()

    spaceIdx.readState = function(self, a, b)
        return M.readState(self, a, b)
    end
    spaceIdx.writeState = function(self, state)
        return M.writeState(self, state)
    end

    util.onSpaceChanged = function(space)
        registerSimProjection(space)
    end
    util.onProblemGoalSet = M.onProblemGoalSet
end

install()

M.getKind = function(space) return util.getSpaceKind(space) end
M.hasBinding = M.hasBinding
M.registerSimProjection = registerSimProjection
M.makeDummyProjection = makeDummyProjection
M.withAppliedState = withAppliedState
M.getPosition = getPosition
M.getQuaternion = getQuaternion
M.poseOptions = poseOptions

-- Direct state I/O reads and writes scene objects/joints.  Keep automatic
-- thread switching disabled for the duration of each call, so scripts using
-- space:readState()/space:writeState() or osim.readState()/writeState()
-- directly do not need to manage stepping.  Normal use goes through
-- simOMPL-2, which installs the compatibility layer first; the guard keeps
-- standalone requires of this module working as well.
if compat.withStepping then
    local rawReadState, rawWriteState = M.readState, M.writeState
    M.readState = function(...) return compat.withStepping(rawReadState, ...) end
    M.writeState = function(...) return compat.withStepping(rawWriteState, ...) end
end

return M
