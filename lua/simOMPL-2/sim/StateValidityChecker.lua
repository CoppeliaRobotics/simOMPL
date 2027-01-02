-- Collision-based state validity checker for the pure-Lua simOMPL-2 shim.
--
-- The checker is a callable Lua table so it can be passed directly to
-- ompl-lua's SpaceInformation:setStateValidityChecker.  It temporarily writes
-- each checked state to the bound scene objects/joints, runs CoppeliaSim
-- collision detection through the sim-2 API, and restores the scene state.

local util = require 'simOMPL-2.util'
local compat = require 'simOMPL-2.compat'
local StateSpace = require 'simOMPL-2.sim.StateSpace'

local M = {}
local Checker = {}
Checker.__index = Checker

local function normalizePairObjects(pairs)
    local objects = {}
    for i = 1, #pairs do
        local handle = pairs[i]
        if handle >= 0 then
            objects[i] = util.simObject(handle, 'collision pair')
        end
    end
    return objects
end

function Checker:setCollisionPairs(collisionPairs)
    local pairs = util.collisionPairs(collisionPairs)
    self.pairs = pairs
    self.pairObjects = normalizePairObjects(pairs)
    return self
end

function Checker:getCollisionPairs()
    local ret = {}
    for i = 1, #self.pairs do ret[i] = self.pairs[i] end
    return ret
end

function Checker:isValid(state)
    if #self.pairs == 0 then return true end
    local space = self.space
    local st = util.toState(space, state)
    local guard = StateSpace.newStateGuard(space)
    local valid = true
    local ok, err = pcall(function()
        StateSpace.writeState(space, st)
        for i = 1, #self.pairs, 2 do
            local collider = self.pairObjects[i]
            local collidee = self.pairObjects[i + 1]
            if collider and collidee and collider:checkCollision(collidee) then
                valid = false
                break
            end
        end
    end)
    guard:restore()
    if not ok then error(err, 2) end
    return valid
end

function Checker:clearance(state)
    return 0.0
end

function Checker:getSpaceInformation()
    return self.si
end

function Checker:isCallback()
    return true
end

function Checker:isInstanceOf(cls)
    return cls == M.StateValidityChecker or cls == Checker
end

-- isValid writes the checked state to the bound scene objects/joints and
-- queries collision state.  Direct calls therefore need stepping protection
-- too, not only calls made through SpaceInformation:isValid (which is
-- guarded by the compatibility layer).
if compat.withStepping then
    local rawIsValid = Checker.isValid
    Checker.isValid = function(self, state)
        return compat.withStepping(rawIsValid, self, state)
    end
end

-- @fun {lua_only=true} StateValidityChecker create a collision checker bound to simulator objects
-- @arg table si an ob.SpaceInformation object
-- @arg {type='handle[]',default={}} collisionPairs flat list of collider/collidee handles or sim-2 objects
-- @ret table checker callable checker object
function M.StateValidityChecker(si, collisionPairs)
    assert(type(si) == 'userdata', 'StateValidityChecker: expected a SpaceInformation')
    local self = setmetatable({}, Checker)
    self.si = si
    self.space = si:getStateSpace()
    self.pairs = {}
    self.pairObjects = {}
    self:setCollisionPairs(collisionPairs)
    return setmetatable(self, {
        __index = Checker,
        __call = function(checker, state) return checker:isValid(state) end,
    })
end

M.Checker = Checker
return M
