local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local si = ob.SpaceInformation(ob.RealVectorStateSpace(2)); si:getStateSpace():setBounds(-1,1)
si:setStateValidityChecker(function() return true end)
si:setup()
local g = ob.GoalSampleableRegion(si,
  function(state) local r=state:getReals(); return math.sqrt((r[1]-0.8)^2+(r[2]-0.8)^2) end,
  function() return {0.8,0.8} end, 4)
g:setThreshold(0.05)
assert(g:isSatisfied({0.8,0.8}))
local pdef = ob.ProblemDefinition(si); pdef:setStartAndGoalStates({-0.8,-0.8},{0.8,0.8})
pdef:setGoal(g)
local planner = og.RRTConnect(si); planner:setProblemDefinition(pdef)
assert(planner:solve(1.0))
local path = pdef:getSolutionPath(); assert(path:check())
assert(path:length() > 0)
-- PRM planning with a sampleable callback goal
local si2 = ob.SpaceInformation(ob.RealVectorStateSpace(2)); si2:getStateSpace():setBounds(-1,1)
si2:setStateValidityChecker(function() return true end)
si2:setup()
local p2 = ob.ProblemDefinition(si2); p2:setStartAndGoalStates({-0.8,-0.8},{0.8,0.8})
local prm = og.PRM(si2); prm:setProblemDefinition(p2)
local ok = prm:solve(0.2)
assert(ok)
print('TEST6_OK')
