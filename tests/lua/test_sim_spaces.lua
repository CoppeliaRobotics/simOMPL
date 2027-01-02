local ompl = require 'simOMPL-2'
local ob = ompl.base
local osim = ompl.sim
local sim = require 'sim-2'
local function approx(a,b,tol) tol=tol or 1e-4; assert(math.abs(a-b)<=tol, string.format('%g ~= %g',a,b)) end
local function yawOf(obj)
    local q = obj:getQuaternion():data()
    local qx, qy, qz, qw = q[1], q[2], q[3], q[4]
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
end
local shape = sim.scene:createObject{type = 'shape', cube = {size = {0.1, 0.1, 0.1}}}
shape:setPosition({0,0,0})
-- Position2D
local s2 = osim.Position2DStateSpace('p2', shape, {-2,-2}, {2,2}, false, 1.0, -1)
s2:writeState({0.4,-0.5}); local p=shape:getPosition(); approx(p[1],0.4); approx(p[2],-0.5)
local st=s2:readState(); approx(st:getReals()[1],0.4); approx(st:getReals()[2],-0.5)
-- Manually created states, and reading the bound object into an existing state
local manual = ob.State(s2, {0.7, 0.8})
approx(manual:getReals()[1], 0.7); approx(manual:getReals()[2], 0.8)
s2:writeState(manual)
local filled = s2:allocState()
s2:readState(filled)
approx(filled:getReals()[1], 0.7); approx(filled:getReals()[2], 0.8)
-- Read from a different scene object (e.g. a goal dummy) instead of the bound shape
local goalDummy = sim.scene:createObject{type = 'dummy', size = 0.05}
goalDummy:setPosition({-0.6, 0.3, 0})
local fromGoal = s2:readState(goalDummy)
approx(fromGoal:getReals()[1], -0.6); approx(fromGoal:getReals()[2], 0.3)
local fromGoalHandle = s2:readState(goalDummy.handle)
approx(fromGoalHandle:getReals()[1], -0.6)
local goalFilled = ob.State(s2)
s2:readState(goalDummy, goalFilled)
approx(goalFilled:getReals()[2], 0.3)
s2:readState(goalFilled, goalDummy)
approx(goalFilled:getReals()[1], -0.6)
local stillBound = s2:readState()
approx(stillBound:getReals()[1], 0.7); approx(stillBound:getReals()[2], 0.8)
-- Position3D
local s3 = osim.Position3DStateSpace('p3', shape, {-2,-2,-2}, {2,2,2}, true, 1.0, -1)
s3:writeState({0.1,0.2,0.3}); p=shape:getPosition(); approx(p[1],0.1); approx(p[2],0.2); approx(p[3],0.3)
st=s3:readState(); approx(st:getReals()[3],0.3)
assert(s3:getDefaultProjection():getDimension()==3)
-- Pose3D
local sp = osim.Pose3DStateSpace('p3d', shape, {-2,-2,-2}, {2,2,2}, true, 1.0, -1)
local qz, qw = math.sin(0.25), math.cos(0.25)
sp:writeState({0.5,0.6,0.7, 0,0,qz,qw})
p=shape:getPosition(); approx(p[1],0.5); approx(p[2],0.6); approx(p[3],0.7)
local q=shape:getQuaternion():data(); approx(math.abs(q[3]), math.abs(qz), 1e-3); approx(math.abs(q[4]), math.abs(qw), 1e-3)
local stp=sp:readState(); local r=stp:getReals(); approx(r[1],0.5); approx(r[2],0.6); approx(r[3],0.7)
approx(math.abs(r[6]), math.abs(qz), 1e-3); approx(math.abs(r[7]), math.abs(qw), 1e-3)
assert(sp:getDefaultProjection():getDimension()==3)
-- Bound Dubins
local sd = osim.DubinsStateSpace('dub', shape, {-2,-2}, {2,2}, true, 1.0, -1, 0.5, false)
assert(sd:getDimension()==3)
sd:writeState({0.2,0.3,0.4}); p=shape:getPosition(); approx(p[1],0.2); approx(p[2],0.3)
approx(yawOf(shape), 0.4, 1e-3)
local stt=sd:readState(); approx(stt:getReals()[1],0.2); approx(stt:getReals()[3],0.4,1e-3)
print('TEST8_OK')
