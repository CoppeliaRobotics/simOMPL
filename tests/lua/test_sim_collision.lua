local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local osim = ompl.sim
local sim = require 'sim-2'
local function approx(a,b,tol) tol=tol or 1e-5; assert(math.abs(a-b) <= tol, string.format('%g ~= %g', a,b)) end
local function posOf(obj) return obj:getPosition() end
local function yawOf(obj)
    local q = obj:getQuaternion():data()
    local qx, qy, qz, qw = q[1], q[2], q[3], q[4]
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
end

-- Load a scene with real collidable shapes (newly-created pure shapes in headless mode
-- do not have collision objects ready, so use scene shapes for collision tests).
assert(_G.SIMOMPL_TEST_SCENES ~= nil, 'SIMOMPL_TEST_SCENES is not set')
sim.app:loadScene(_G.SIMOMPL_TEST_SCENES .. '/mobileRobotPathPlanning.ttt')
local robot = sim.scene:getObject('/Obstacle')
local body = sim.scene:getObject('/mobileRobot/body')
local startPos = posOf(robot)
local bodyPos = posOf(body)
local goalDummy = sim.scene:createObject{type = 'dummy', size = 0.05}
goalDummy:setPosition({0.3, 0.8, 0.05})
goalDummy:setQuaternion({0, 0, math.sin(0.1), math.cos(0.1)}) -- yaw = 0.2

-- Bound Pose2D state space on a scene shape
local space = osim.Pose2DStateSpace('robotPose', robot, {-2,-2}, {2,2}, true, 1.0, -1)
assert(space:getDimension()==3)
assert(space:getKind()==ob.StateSpaceKind.SimPose2D)
-- Read a goal pose from a different object (the goal dummy) instead of the bound robot
local goalPose = space:readState(goalDummy)
approx(goalPose:getReals()[1], 0.3); approx(goalPose:getReals()[2], 0.8); approx(goalPose:getReals()[3], 0.2, 1e-3)
local st = space:readState()
local r = st:getReals()
approx(r[1], startPos[1]); approx(r[2], startPos[2]); approx(r[3], 0, 1e-3)
local target = ob.State(space, {0.5, 0.25, 0.3})
space:writeState(target)
local p = posOf(robot); approx(p[1],0.5); approx(p[2],0.25)
approx(yawOf(robot), 0.3, 1e-3)
space:writeState(st)

local si = ob.SpaceInformation(space)
local checker = osim.StateValidityChecker(si, {robot, body})
assert(#checker:getCollisionPairs()==2)
si:setStateValidityChecker(checker)
si:setup()
assert(si:isValid(space:readState()))
assert(not si:isValid({bodyPos[1], bodyPos[2], 0}))
assert(si:isValid({0.5,0.25,0}))
local post = posOf(robot); approx(post[1], startPos[1], 1e-4); approx(post[2], startPos[2], 1e-4)

-- Dummy-pair goal
local goal = osim.DummyPairGoal(si, robot, goalDummy, 0.05, {1,1,1,0}, -1)
assert(goal:getType()==ob.GoalType.any)
assert(goal:isSatisfied({0.3,0.8,0}))
assert(not goal:isSatisfied({-1,-1,0}))
approx(goal:getTolerance(), 0.05)
goal:setTolerance(0.1); approx(goal:getTolerance(), 0.1)
goal:setTolerance(0.05)
assert(goal:getMetric()[1]==1)

local proj = space:getDefaultProjection()
assert(proj and proj:getDimension()==2)
approx(proj:project({0.4,0.2,0})[1],0.4)

-- Solve with RRT (any-goal planner) using the dummy goal; obstacle pair is enabled.
local pdef = ob.ProblemDefinition(si)
pdef:addStartState(st)
pdef:setGoal(goal)
assert(space:getDefaultProjection():getDimension()==3) -- dummy-pair projection (x,y,z metric)
local rrt = og.RRT(si)
rrt:setProblemDefinition(pdef)
print('solving dummy goal')
local solved, status = rrt:solve(5.0)
print('dummy solve', solved, status:asString())
assert(solved)
assert(pdef:hasSolution())
local path = pdef:getSolutionPath()
assert(path:getStateCount()>=2)
assert(path:check())
space:writeState(st)

-- Switching goals through SimpleSetup refreshes the automatic projection.
local ssRefresh = og.SimpleSetup(si)
ssRefresh:setGoal(goal)
assert(space:getDefaultProjection():getDimension()==3)
ssRefresh:setStartAndGoalStates({-0.5,-0.5,0}, {0.5,0.5,0})
assert(space:getDefaultProjection():getDimension()==2)
ssRefresh:setGoal(goal)
assert(space:getDefaultProjection():getDimension()==3)
ssRefresh:setGoalState({0.3,0.8,0}, 0.05)
assert(space:getDefaultProjection():getDimension()==2)

-- 3D position space for marker drawing
local robot3 = sim.scene:createObject{type = 'shape', cube = {size = {0.1, 0.1, 0.1}}}
robot3:setPosition({-1,-1,-1})
local space3 = osim.Position3DStateSpace('robot3', robot3, {-1.5,-1.5,-1.5}, {1.5,1.5,1.5}, true, 1.0, -1)
assert(space3:getDimension()==3)
local si3 = ob.SpaceInformation(space3)
si3:setStateValidityChecker(function() return true end)
local pdef3 = ob.ProblemDefinition(si3)
pdef3:setStartAndGoalStates({-1,-1,-1},{1,1,1})
local pc = og.RRTConnect(si3); pc:setProblemDefinition(pdef3)
assert(pc:solve(2.0))
local path3 = pdef3:getSolutionPath()
local p3 = space3:getDefaultProjection(); assert(p3:getDimension()==3)
local markers = osim.drawPath(path3, {lineSize=0.01, color='red'})
assert(#markers==1)
assert(markers[1].type=='marker')
assert(markers[1].marker.points:cols() == (path3:getStateCount()-1)*2)
local pd3 = pc:getPlannerData()
local markers2 = osim.drawPlannerData(pd3, {pointSize=0.02, lineSize=0.01, color={0.5,0.5,0.5}})
assert(#markers2==4)
for _, marker in ipairs(markers2) do
    assert(marker.type=='marker' and marker:isValid())
end
osim.removeMarkers(markers)
osim.removeMarkers(markers2)
approx(osim.projectedPathLength(path3), path3:length(), 1e-3)
local rev = osim.getReversedPath(path3)
approx(rev:length(), path3:length(), 1e-3)
assert(osim.getPathStateCount(path3)==path3:getStateCount())
assert(osim.getPathState(path3, 1):getReals()[1] ~= nil)

local g3 = ob.GoalStates(si3)
osim.setGoalStates(g3, {{1,1,1},{0.5,0.5,0.5}})
assert(g3:getStateCount()==2)

local s4 = osim.readState(space3)
space3:writeState({0.2,0.2,0.2})
osim.writeState(space3, s4)
print('TEST3_OK')
