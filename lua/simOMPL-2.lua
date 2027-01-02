-- simOMPL-2: pure-Lua CoppeliaSim extension for the ompl-lua bindings.
--
--     local ompl = require 'simOMPL-2'
--     local ob = ompl.base
--     local og = ompl.geometric
--     local osim = ompl.sim
--
-- The base and geometric namespaces are provided by the ompl-lua LuaRock.
-- This module adds the CoppeliaSim-specific pieces: state spaces bound to
-- joints and scene objects, state read/write, collision-based state validity
-- checking, dummy-pair goals and marker drawing.

local ompl = require 'ompl'
local compat = require 'simOMPL-2.compat'

compat.install(ompl)

local sim = require 'simOMPL-2.sim'
ompl.sim = sim
ompl.withStepping = compat.withStepping

-- Historical aliases.
ompl.GoalType = ompl.base.GoalType
ompl.PlannerStatus = ompl.base.PlannerStatus
ompl.Cost = ompl.base.Cost
ompl.PlannerTerminationCondition = ompl.base.PlannerTerminationCondition

-- Minimal compatibility surface for scripts that used ompl.plugin only for
-- version/logging/kind queries.  There is no C++ plugin anymore.
ompl.plugin = {
    getOMPLVersion = function() return ompl.version end,
    setLogLevel = ompl.setLogLevel,
    getLogLevel = ompl.getLogLevel,
    LogLevel = ompl.LogLevel,
    StateSpaceKind = ompl.StateSpaceKind,
}

return ompl
