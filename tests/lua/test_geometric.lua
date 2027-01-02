local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local function approx(a,b,tol) tol=tol or 1e-6; assert(math.abs(a-b)<=tol, string.format('%g ~= %g',a,b)) end
local function expectError(fn, ...) assert(not pcall(fn, ...), 'expected error') end

-- Projection evaluator callback and setCellSizes
local rv = ob.RealVectorStateSpace(3); rv:setBounds(-1,1); rv:setup()
local pe = ob.ProjectionEvaluator(rv, 2, function(state) local r=state:getReals(); return {r[1], r[2]} end)
assert(pe:getDimension()==2)
local pr = pe:project({0.2,0.3,0.4}); approx(pr[1],0.2); approx(pr[2],0.3)
pe:setCellSizes({0.2,0.3}); assert(pe:getCellSizes()[1]==0.2)
pe:setCellSizes(1, 0.4); assert(pe:getCellSizes()[2]==0.4)
pe:mulCellSizes(2); assert(pe:getCellSizes()[1]==0.4)
assert(pe:userConfigured())
pe:setup()
pe:getSpace():getDimension()

-- Subspace projection
local c = ob.CompoundStateSpace()
c:addSubspace(ob.RealVectorStateSpace(2), 1.0)
c:addSubspace(ob.SO2StateSpace(), 1.0)
c:getSubspace(0):setBounds(-1,1)
c:setup()
local sub = ob.ProjectionEvaluator:fromSubspace(c, 0)
sub:setup()
assert(sub:getDimension()==2)
c:registerDefaultProjection(sub)
local csi = ob.SpaceInformation(c)
csi:setStateValidityChecker(function() return true end)
csi:setup()
local cp = c:getDefaultProjection()
assert(cp and cp:getDimension()==2)
local cstate = ob.State(c, {0.25, -0.5, 0.1})
local proj = cp:project(cstate); approx(proj[1],0.25); approx(proj[2],-0.5)

-- State / SI operations
local si = ob.SpaceInformation(ob.RealVectorStateSpace(2)); si:getStateSpace():setBounds(-2,2); si:setup()
local a,b = si:allocState(), si:allocState()
a:setReals({-1,-1}); b:setReals({1,1})
assert(si:equalStates(a,a:copy()))
approx(si:distance(a,b), math.sqrt(8))
assert(si:checkMotion(a,b))
local c1 = si:cloneState(a); assert(c1:getReals()[1]==-1)
si:enforceBounds(ob.State(si:getStateSpace(), {5,5}))
local clamped = si:enforceBounds({5,5})
assert(ob.State:isstate(clamped)); approx(clamped:getReals()[1], 2)
local bounds = si:getStateSpace():getBounds(); assert(bounds:getLow(0)==-2)
si:getStateSpace():setBounds(bounds)
local within = si:satisfiesBounds({3,0}); assert(within==false)
-- set resolution
si:setStateValidityCheckingResolution(0.02); approx(si:getStateValidityCheckingResolution(),0.02)
-- setup a fresh SI to avoid recomputing extent issues
local si2 = ob.SpaceInformation(ob.RealVectorStateSpace(2)); si2:getStateSpace():setBounds(-2,2); si2:setup()
local st = ob.State(si2:getStateSpace(), {1,1})
local path = og.PathGeometric(si2, { {-1,-1}, {1,1} })
assert(path:getStateCount()==2)
local pathTwo = og.PathGeometric(si2, {-1,-1}, {1,1}); assert(pathTwo:getStateCount()==2)
local oneState = ob.State(si2:getStateSpace(), {0,0}); local pathOne = og.PathGeometric(si2, oneState); assert(pathOne:getStateCount()==1)

-- Path operations and cost
local obj = ob.PathLengthOptimizationObjective(si2)
approx(path:cost(obj):value(), math.sqrt(8))
path:setState(1,{1,-1}); approx(path:length(), math.sqrt(4))
path:append({1,1}); assert(path:getStateCount()==3)
path:prepend({-1,1}); assert(path:getStateCount()==4)
local p2 = og.PathGeometric(si2, {{0,0},{0.5,0.5}})
path:appendPath(p2); assert(path:getStateCount()==6)
path:random(); assert(path:getStateCount()==2)
assert(path:randomValid(20))
path:interpolate(8); assert(path:getStateCount()>=8)
path:subdivide(); local n = path:getStateCount(); assert(n>=14)
local p3 = path:copy(); p3:overlay(p2); assert(p3:getStateCount()>=n)
p3:keepBefore({0,0}); p3:keepAfter({0,0})
path:printAsMatrix(); path:print()
local simpl = og.PathSimplifier(si2)
assert(simpl:simplify(path, 0.05, true) == true)
assert(type(simpl:reduceVertices(path, 1, 1, 0.5)) == 'boolean')
assert(type(simpl:collapseCloseVertices(path, 1, 1)) == 'boolean')
simpl:smoothBSpline(path, 1)
assert(type(simpl:ropeShortcutPath(path, 0.5, 0.1)) == 'boolean')
assert(type(simpl:partialShortcutPath(path, 1, 1, 0.5, 0.01)) == 'boolean')
assert(type(simpl:findBetterGoal(path, 0.01, 1, 0.5, 0.01)) == 'boolean')
simpl:setFreeStates(false); assert(simpl:getFreeStates()==false)

-- GoalState without state must fail cleanly at solve time
local si3 = ob.SpaceInformation(ob.RealVectorStateSpace(2)); si3:getStateSpace():setBounds(-1,1); si3:setup()
local pd3 = ob.ProblemDefinition(si3); pd3:addStartState({0,0})
local empty = ob.GoalState(si3); pd3:setGoal(empty)
local rrt = og.RRT(si3); rrt:setProblemDefinition(pd3)
expectError(rrt.solve, rrt, 0.01)
local emptyStates = ob.GoalStates(si3); pd3:setGoal(emptyStates)
expectError(rrt.solve, rrt, 0.01)

-- Planner catalog
local catalogStatus = {}
for _,name in ipairs(og.plannerNames) do
  if name == 'STRRTstar' then
    -- STRRTstar requires a SpaceTimeStateSpace, so it should reject a plain SE2 space.
    local badSi = ob.SpaceInformation(ob.SE2StateSpace()); badSi:getStateSpace():setBounds(-1,1); badSi:setup()
    expectError(og[name], badSi)
  else
    local psi = ob.SpaceInformation(ob.SE2StateSpace())
    psi:getStateSpace():setBounds(-1,1)
    local planner = og[name](psi)
    assert(type(planner:getName()) == 'string' and #planner:getName() > 0, 'planner name missing for ' .. name)
    catalogStatus[name] = true
  end
end
assert(og.RRTConnect(ob.SpaceInformation(ob.SE2StateSpace())):getName() == 'RRTConnect')
local specs = og.RRT(ob.SpaceInformation(ob.SE2StateSpace())):getSpecs(); assert(type(specs.directed)=='boolean' and type(specs.recognizedGoal)=='number')

-- params
local psi = ob.SpaceInformation(ob.SE2StateSpace()); psi:getStateSpace():setBounds(-1,1)
local rr = og.RRT(psi)
local names, values = rr:getParamNames(), rr:getParamValues()
assert(#names == #values and #names > 0)
assert(rr:setParams({range = '0.3', goal_bias = '0.1'}))
approx(tonumber(rr:getParam('range')), 0.3)
assert(rr:getParam('range') ~= nil)

-- SimpleSetup default planner and planner allocator
local ss1 = og.SimpleSetup(ob.SE2StateSpace())
ss1:getStateSpace():setBounds(-1,1)
ss1:setStateValidityChecker(function() return true end)
ss1:setStartAndGoalStates({-0.8,-0.8,0},{0.8,0.8,0})
assert(ss1:solve(1.0))
assert(ss1:getPlanner() ~= nil and ss1:getSolutionPath() ~= nil)
local ss2 = og.SimpleSetup(ob.SE2StateSpace())
ss2:getStateSpace():setBounds(-1,1)
ss2:setPlannerAllocator(function(si) return og.RRT(si) end)
ss2:setStateValidityChecker(function() return true end)
ss2:setStartAndGoalStates({-0.8,-0.8,0},{0.8,0.8,0})
assert(ss2:solve(1.0))
assert(ss2:getPlanner():getName() == 'RRT')
-- GoalStates sampleable goal and multiple starts
local ss3 = og.SimpleSetup(ob.RealVectorStateSpace(2)); ss3:getStateSpace():setBounds(-1,1)
ss3:setStateValidityChecker(function() return true end)
local gs = ob.GoalStates(ss3:getSpaceInformation()); gs:addState({0.8,0.8}); gs:addState({-0.8,0.8})
ss3:setGoal(gs); ss3:addStartState({0,0}); ss3:setPlanner(og.RRTConnect(ss3:getSpaceInformation()))
assert(ss3:solve(1.0))
assert(ss3:getSolutionPath():getStateCount()>=2)
print('TEST5_OK')
