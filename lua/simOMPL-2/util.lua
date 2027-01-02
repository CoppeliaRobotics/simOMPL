-- Shared helpers for the pure-Lua simOMPL-2 shim.
--
-- The shim is built on top of the ompl-lua LuaRock and only adds the
-- CoppeliaSim-specific pieces (bound state spaces, state I/O, collision
-- checking, dummy goals and marker drawing).

local M = {}

local sim2Module
local sim2Loaded = false

-- The sim-2 API is loaded lazily so that the OMPL compatibility layer can be
-- used (and unit-tested) without a running CoppeliaSim instance.
function M.getSim2()
    if not sim2Loaded then
        sim2Loaded = true
        local ok, mod = pcall(require, 'sim-2')
        if ok then sim2Module = mod end
    end
    return sim2Module
end

-- Normalize a CoppeliaSim object/joint handle to an integer handle.
function M.objectHandle(value, what)
    if type(value) == 'number' then return value end
    local s = M.getSim2()
    if s and s.Object:isobject(value) then
        local ok, result = pcall(s.Object.tohandle, s.Object, value)
        if ok and type(result) == 'number' then return result end
    end
    error((what or 'object') .. ': invalid CoppeliaSim object handle', 2)
end

-- Normalize a CoppeliaSim object/joint to a sim-2 object wrapper.
function M.simObject(value, what)
    local s = M.getSim2()
    if not s then error((what or 'object') .. ': the sim-2 API is not available', 2) end
    if s.Object:isobject(value) then return value end
    return s.Object:toobject(M.objectHandle(value, what))
end

function M.objectHandles(values, what)
    if type(values) ~= 'table' then error((what or 'handles') .. ': expected a table of handles', 2) end
    local ret = {}
    for i = 1, #values do ret[i] = M.objectHandle(values[i], what) end
    return ret
end

-- Normalize a flat pair-list of collider/collidee handles.
function M.collisionPairs(values)
    if values == nil then return {} end
    local ret = M.objectHandles(values, 'collisionPairs')
    if #ret % 2 ~= 0 then error('collisionPairs must contain an even number of handles', 2) end
    return ret
end

-- ---------------------------------------------------------------------------
-- State-space metadata
--
-- sol2 userdata compare by underlying object with '==', but table keys use
-- raw identity and a fresh userdata wrapper may be returned for the same
-- subspace. Store metadata in a small list and look it up through '=='.
-- ---------------------------------------------------------------------------
local spaceRegistry = {}

function M.registerSpace(space, meta)
    for i = #spaceRegistry, 1, -1 do
        if spaceRegistry[i].space == space then
            spaceRegistry[i].meta = meta
            return meta
        end
    end
    spaceRegistry[#spaceRegistry + 1] = {space = space, meta = meta}
    return meta
end

function M.getSpaceMeta(space)
    for i = #spaceRegistry, 1, -1 do
        if spaceRegistry[i].space == space then return spaceRegistry[i].meta end
    end
    return nil
end

function M.updateSpaceMeta(space, updates)
    local meta = M.getSpaceMeta(space)
    if not meta then
        meta = {}
        M.registerSpace(space, meta)
    end
    for k, v in pairs(updates) do meta[k] = v end
    return meta
end

-- StateSpaceKind values kept compatible with the former simOMPL-2 plugin.
local K = {
    realVector = 71001,
    SO2 = 71002,
    SO3 = 71003,
    SE2 = 71004,
    SE3 = 71005,
    Dubins = 71006,
    ReedsShepp = 71007,
    Compound = 71008,
    Discrete = 71009,
    Time = 71010,
    SpaceTime = 71011,
    SimPosition2D = 71012,
    SimPosition3D = 71013,
    SimPose2D = 71014,
    SimPose3D = 71015,
    SimJoint = 71016,
    SimCyclicJoint = 71017,
    SimDubins = 71018,
}
M.StateSpaceKind = K

local TYPE_KIND = {
    [1] = K.realVector,
    [2] = K.SO2,
    [3] = K.SO3,
    [4] = K.SE2,
    [5] = K.SE3,
    [6] = K.Time,
    [7] = K.Discrete,
    [8] = K.Dubins,
    [9] = K.ReedsShepp,
}

function M.getSpaceKind(space)
    local meta = M.getSpaceMeta(space)
    if meta and meta.kind then return meta.kind end
    local ok, t = pcall(space.getType, space)
    if ok and TYPE_KIND[t] then return TYPE_KIND[t] end
    if space:isCompound() then
        -- SpaceTimeStateSpace is a compound space with a distinct type value
        -- of UNKNOWN; its getVMax() method is the reliable discriminator.
        if pcall(space.getVMax, space) then return K.SpaceTime end
        return K.Compound
    end
    return 0
end

function M.getSpaceWeight(space)
    local meta = M.getSpaceMeta(space)
    return meta and meta.weight or 1.0
end

-- Metadata for goals created by the CoppeliaSim extension (currently the
-- dummy-pair goal).  Goals are matched by '==' for the same reason as spaces.
local goalRegistry = {}

function M.registerGoal(goal, meta)
    for i = #goalRegistry, 1, -1 do
        if goalRegistry[i].goal == goal then
            goalRegistry[i].meta = meta
            return meta
        end
    end
    goalRegistry[#goalRegistry + 1] = {goal = goal, meta = meta}
    return meta
end

function M.getGoalMeta(goal)
    for i = #goalRegistry, 1, -1 do
        if goalRegistry[i].goal == goal then return goalRegistry[i].meta end
    end
    return nil
end

-- ---------------------------------------------------------------------------
-- State helpers
-- ---------------------------------------------------------------------------
local stateMetatable

function M.isState(value)
    if type(value) ~= 'userdata' then return false end
    if not stateMetatable then
        local ob = require('ompl').base
        local probe = ob.SO2StateSpace():allocState()
        stateMetatable = debug.getmetatable(probe)
    end
    return debug.getmetatable(value) == stateMetatable
end

-- Accept either an ompl-lua State userdata or a table of real values.
function M.toState(space, value)
    if M.isState(value) then return value end
    if type(value) == 'table' then
        local state = space:allocState()
        state:setReals(value)
        return state
    end
    error('expected a State or a table of real values', 2)
end

function M.withState(space, value, fn)
    return fn(M.toState(space, value))
end

function M.numbers(values, expected, what)
    if type(values) ~= 'table' then error((what or 'data') .. ': expected a table of numbers', 2) end
    local ret = {}
    for i = 1, #values do
        if type(values[i]) ~= 'number' then error((what or 'data') .. ': expected numbers', 2) end
        ret[i] = values[i]
    end
    if expected ~= nil and #ret ~= expected then
        error(string.format('%s: expected %d values, got %d', what or 'data', expected, #ret), 2)
    end
    return ret
end

-- Return the __index method table of a sol2 userdata so that compatibility
-- methods can be installed on a usertype.
function M.methods(object)
    local mt = debug.getmetatable(object)
    assert(type(mt) == 'table' and type(mt.__index) == 'table', 'unexpected userdata metatable')
    return mt.__index
end

return M
