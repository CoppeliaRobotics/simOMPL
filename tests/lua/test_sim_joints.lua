local ompl = require 'simOMPL-2'
local ob = ompl.base
local osim = ompl.sim
local sim = require 'sim-2'
local function approx(a,b,tol) tol=tol or 1e-5; assert(math.abs(a-b)<=tol, string.format('%g ~= %g',a,b)) end
assert(_G.SIMOMPL_TEST_SCENES ~= nil, 'SIMOMPL_TEST_SCENES is not set')
sim.app:loadScene(_G.SIMOMPL_TEST_SCENES .. '/simpleManipulatorPathPlanning.ttt')
local j1 = sim.Object(21)
local j2 = sim.Object(24)
local cyclicJoint = sim.Object(65)
local old1, old2 = j1.joint.position, j2.joint.position

-- Bound joint spaces
local js = osim.JointStateSpace('j1', j1, true, 1.0)
assert(js:getDimension()==1)
local j1Bounds = j1.joint.bounds
local jsBounds = js:getBounds()
approx(jsBounds:getLow(0), j1Bounds[1]); approx(jsBounds:getHigh(0), j1Bounds[2])
assert(not pcall(function() osim.JointStateSpace('old', j1, {-1.5}, {1.5}, true, 1.0) end),
    'JointStateSpace must not accept manual bounds')
local st = js:readState(); approx(st:getReals()[1], old1)
js:writeState({0.5}); approx(j1.joint.position, 0.5)
js:writeState(st); approx(j1.joint.position, old1, 1e-4)
assert(js:getDefaultProjection():getDimension()==1)

local cjs = osim.CyclicJointStateSpace('cyclic', cyclicJoint, true, 1.0)
assert(cjs:getDimension()==1)
local cst = cjs:readState()
cjs:writeState({0.25}); approx(cyclicJoint.joint.position, 0.25, 1e-4)
cjs:writeState(cst)

-- Automatic joint type selection
local auto1 = osim.StateSpaceForJoint('auto1', j1, true, 0.75)
assert(auto1:isInstanceOf(osim.JointStateSpace))
assert(auto1:getKind()==ob.StateSpaceKind.SimJoint)
-- Read the same joint-space type from a different joint object
local fromJ2 = auto1:readState(j2)
approx(fromJ2:getReals()[1], j2.joint.position, 1e-4)
local auto2 = osim.StateSpaceForJoint('auto2', cyclicJoint, true, 0.75)
assert(auto2:isInstanceOf(osim.CyclicJointStateSpace))
assert(auto2:getKind()==ob.StateSpaceKind.SimCyclicJoint)
-- getDimensionName inherited from RealVectorStateSpace
local _ = auto1:getDimensionName(0)

-- Default component weight is used when adding a subspace
local weighted = osim.JointStateSpace('weighted', j1, false, 0.75)
local wc = ob.CompoundStateSpace(); wc:addSubspace(weighted); approx(wc:getSubspaceWeight(0), 0.75)

-- Compound of two joints
local c = osim.StateSpaceForJoints({j1, j2}, {true, false}, {1.0, 0.5}, {'j1','j2'})
assert(c:getDimension()==2)
assert(c:getSubspaceCount()==2)
approx(c:getSubspaceWeight(0), 1.0); approx(c:getSubspaceWeight(1), 0.5)
assert(c:getSubspace(0):getKind()==ob.StateSpaceKind.SimJoint)
local cp = c:getDefaultProjection()
assert(cp and cp:getDimension()==1)
local cst2 = osim.readState(c)
approx(cst2:getReals()[1], old1, 1e-4); approx(cst2:getReals()[2], old2, 1e-4)
osim.writeState(c, {0.3, 0.4})
approx(j1.joint.position, 0.3, 1e-4); approx(j2.joint.position, 0.4, 1e-4)
osim.writeState(c, cst2)

-- check compound default projection reflects first selected subspace
local pp = cp:project({0.7, 0.2})
approx(pp[1], 0.7)

j1.joint.position = old1; j2.joint.position = old2
print('TEST4_OK')
