local simOMPL = loadPlugin 'simOMPL-2'
local sim = require 'sim-1'

-- @fun setGoalStates set multiple goal states at once, equivalent to calling simOMPL.setGoalState, simOMPL.addGoalState, simOMPL.addGoalState...
-- @arg string taskHandle the handle of the task
-- @arg matrix states a matrix of states, one state per column
-- @cats task, goal
function simOMPL.setGoalStates(taskHandle, states)
    assert(states:cols() > 0)
    simOMPL.setGoalState(taskHandle, states:coldata(1))
    for i = 2, #states do simOMPL.addGoalState(taskHandle, state:coldata(i)) end
end

-- @fun getPathStateCount get the number of states in the given path
-- @arg string taskHandle the handle of the task
-- @arg matrix path the path, as returned by simOMPL.getPath
-- @ret int count the number of states in the path
-- @cats path, state
function simOMPL.getPathStateCount(taskHandle, path)
    return path:cols()
end

-- @fun getPathState extract the state at specified index from the given path
-- @arg string taskHandle the handle of the task
-- @arg matrix path the path, as returned by simOMPL.getPath
-- @arg int index the index, starting from 1
-- @ret vector state a state extracted from the path
-- @cats path, state
function simOMPL.getPathState(taskHandle, path, index)
    if index == 0 then error('invalid index') end
    if index < 0 then index = path:cols() + index + 1 end
    return path:coldata(index)
end

-- @fun getProjectedPathLength get the length of the path projected onto the default projection
-- @arg string taskHandle the handle of the task
-- @arg matrix path the path, as returned by simOMPL.getPath
-- @ret float length the projected path length
-- @cats path, projection
function simOMPL.getProjectedPathLength(taskHandle, path)
    local pathProjection = simOMPL.projectStates(taskHandle, path)
    local length = 0
    for i = 2, pathProjection:cols() do
        length = length + (pathProjection:col(i) - pathProjection:col(i - 1)):norm()
    end
    return length
end

-- @fun getReversedPath reverse the given path
-- @arg string taskHandle the handle of the task
-- @arg matrix path the path, as returned by simOMPL.getPath
-- @ret matrix reversedPath the reversed path
-- @cats path
function simOMPL.getReversedPath(taskHandle, path)
    local rows, cols = path:rows(), path:cols()
    local p = sim.Matrix(rows, cols)
    for i = 1, cols do
        p:setcoldata(i, path:coldata(cols - i + 1))
    end
    return p
end

-- @fun projectionSize return the dimension of the projection
-- @arg string taskHandle the handle of the task
-- @ret int size of the projection
-- @cats projection
function simOMPL.projectionSize(taskHandle)
    local s = simOMPL.readState(taskHandle)
    local p = simOMPL.projectStates(taskHandle, sim.Vector(s))
    return p:rows()
end

local function __projectionMustBe3D(taskHandle)
    if simOMPL.projectionSize(taskHandle) ~= 3 then
        error('this functions works only with 3D projections (pass useForProjection=1 to createStateSpace wherever appropriate, or otherwise use setProjectionEvaluationCallback to specify a custom projection to map the state into a 3D point)')
    end
end

-- backwards-compatibility shims for sim-1 functions:
local function __colorToTable3(c) return {c.r, c.g, c.b} end
local function __objectToHandle(o) return o.handle end

-- @fun drawPath draw a solution path for the specified motion planning task (as lines)
-- @arg string taskHandle the handle of the task
-- @arg matrix path the path, as returned by simOMPL.getPath
-- @arg {type='float',default=2.} lineSize size of the line (in pixels)
-- @arg {type='color',default='red'} color color of the lines
-- @arg {type='int',default=0} extraAttributes extra attributes to pass to sim.addDrawingObject
-- @ret handle[] dwos a table of handles of new drawing objects
-- @cats path, drawing
function simOMPL.drawPath(taskHandle, path, lineSize, color, extraAttributes)
    __projectionMustBe3D(taskHandle)
    parentObjectHandle = -1
    color = __colorToTable3(color)
    sim.setStepping(true)
    local dwoPath = sim.addDrawingObject(sim.drawing_lines + extraAttributes, lineSize, 0, parentObjectHandle, 99999, color)
    local pathProjection = simOMPL.projectStates(taskHandle, path)
    for i = 2, pathProjection:cols() do
        sim.addDrawingObjectItem(dwoPath, table.add(pathProjection:coldata(i - 1), pathProjection:coldata(i)))
    end
    sim.setStepping(false)
    return {dwoPath}
end

-- @fun drawPlannerData draw planner data (graph) extracted from the specified motion planning task
-- @arg string taskHandle handle of the task
-- @arg {type='float',default=0.02} pointSize size of nodes (in meters)
-- @arg {type='float',default=2.} lineSize size of lines (in pixels)
-- @arg {type='color',default={0.5,0.5,0.5}} color color of nodes and lines
-- @arg {type='color',default={0.5,0.5,0.5}} startColor color of start nodes
-- @arg {type='color',default={0.5,0.5,0.5}} goalColor color of goal nodes
-- @ret handle[] dwos a table of handles of new drawing objects
-- @cats drawing
function simOMPL.drawPlannerData(taskHandle, pointSize, lineSize, color, startColor, goalColor)
    __projectionMustBe3D(taskHandle)
    local states1, tags, tagsReal, edges, edgeWeights, startVertices, goalVertices = simOMPL.getPlannerData(taskHandle)
    local states = simOMPL.projectStates(taskHandle, states1)
    color = __colorToTable3(color)
    startColor = __colorToTable3(startColor)
    goalColor = __colorToTable3(goalColor)
    local dupTol = 0
    local parentHandle = -1
    local maxItemCnt = 999999
    sim.setStepping(true)
    local dwoPoints = sim.addDrawingObject(sim.drawing_spherepoints, pointSize, dupTol, parentHandle, maxItemCnt, color)
    local dwoLines = sim.addDrawingObject(sim.drawing_lines, lineSize, dupTol, parentHandle, maxItemCnt, color)
    local dwoStart = sim.addDrawingObject(sim.drawing_spherepoints, pointSize * 1.5, dupTol, parentHandle, maxItemCnt, startColor)
    local dwoGoal = sim.addDrawingObject(sim.drawing_spherepoints, pointSize * 1.5, dupTol, parentHandle, maxItemCnt, goalColor)
    for i = 1, states:cols() do
        sim.addDrawingObjectItem(dwoPoints, states:coldata(i))
    end
    for i = 1, #edges, 2 do
        sim.addDrawingObjectItem(dwoLines, table.add(states:coldata(edges[i + 0] + 1), states:coldata(edges[i + 1] + 1)))
    end
    for i = 1, #startVertices do
        sim.addDrawingObjectItem(dwoStart, states:coldata(startVertices[i] + 1))
    end
    for i = 1, #goalVertices do
        sim.addDrawingObjectItem(dwoGoal, states:coldata(goalVertices[i] + 1))
    end
    sim.setStepping(false)
    return {dwoPoints, dwoLines, dwoStart, dwoGoal}
end

-- @fun removeDrawingObjects remove the drawing objects created with related functions
-- @arg string taskHandle handle of the task
-- @arg handle[] dwos table of handles to drawing objects, as returned by the functions
-- @cats drawing
function simOMPL.removeDrawingObjects(taskHandle, dwos)
    for i, dwo in ipairs(dwos) do
        dwo = __objectToHandle(dwo)
        sim.removeDrawingObject(dwo)
    end
end

-- @fun createStateSpaceForJoint convenience function that wraps simOMPL.createStateSpace
-- @arg string name name of the state space
-- @arg handle jointHandle handle of the joint
-- @arg {type='int',default=0} useForProjection use for projection
-- @arg {type='float',default=1} weight weight
-- @ret string ssHandle handle of the state space
-- @cats state
function simOMPL.createStateSpaceForJoint(name, jointHandle, useForProjection, weight)
    local sim2 = require 'sim-2'
    jointHandle = sim2.Object:tohandle(jointHandle)
    local cyclic, interval = sim.getJointInterval(jointHandle)
    return simOMPL.createStateSpace(
               name, cyclic and simOMPL.StateSpaceType.cyclic_joint_position or
                   simOMPL.StateSpaceType.joint_position, jointHandle,
               cyclic and {} or {interval[1]}, cyclic and {} or {interval[1] + interval[2]},
               useForProjection, weight
           )
end

-- @fun setStateSpaceForJoints convenience function that wraps simOMPL.setStateSpace
-- @arg string taskHandle the handle of the task
-- @arg handle[] jointHandles handles of the joints
-- @arg {type='int[]',default={}} useForProjection use for projection, same size as jointHandles
-- @arg {type='float[]',default={}} weight weights, same size as jointHandles
-- @cats state
function simOMPL.setStateSpaceForJoints(taskHandle, jointHandles, useForProjection, weights)
    local sim2 = require 'sim-2'
    local ss = {}
    for i, jointHandle in ipairs(jointHandles) do
        jointHandle = sim2.Object:tohandle(jointHandle)
        table.insert(
            ss, simOMPL.createStateSpaceForJoint(
                table.unpack {
                    sim.getObjectAlias(jointHandle, 4), jointHandle, useForProjection[i],
                    weights[i],
                }
            )
        )
    end
    simOMPL.setStateSpace(taskHandle, ss)
end

(require 'simOMPL-2-typecheck')(simOMPL)

return simOMPL
