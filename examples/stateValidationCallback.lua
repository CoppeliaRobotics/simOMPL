-- Port of the embedded script in
-- scenes/pathPlanning/stateValidationCallback-lua.ttt to simOMPL-2.
--
-- Paste this into the "Script" object of /StartConfiguration (replacing the
-- old simOMPL script). Instead of collision pairs, it uses a custom state
-- validity callback: a state is valid when the robot's start shape is between
-- minDistance and maxDistance away from all other collidable objects. The
-- nearest distance segments of valid states are drawn in red.

local sim = require 'sim-2'
local simEigen = require 'simEigen'
local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local osim = ompl.sim

local maxDistance, minDistance
local segContainer, _lineContainer
local collisionPairs
local initPos, initOrient
local space

-- Custom state validation function, equivalent to the old
-- simOMPL.setStateValidationCallback(task, 'stateValidation').  It temporarily
-- applies the provided state to the bound robot, measures the distance,
-- records the nearest-point segment for valid states, and restores the
-- previous state.
local function stateValidation(state)
    -- Read the current state:
    local savedState = space:readState()

    -- Apply the provided state:
    space:writeState(state)

    -- Test the state. Allowed are states where the robot is at least
    -- 'minDistance' away from obstacles, and at most 'maxDistance':
    local res, dist, p1, p2 = collisionPairs[1]:checkDistance(
        collisionPairs[2], {threshold = maxDistance})
    local pass = res and (dist > minDistance)

    -- Following to visualize distances of the states that are valid:
    if pass then
        segContainer:addItems({p1[1], p1[2], p1[3], p2[1], p2[2], p2[3]})
    end

    -- Restore the current state:
    space:writeState(savedState)

    -- Return whether the tested state is valid or not:
    return pass
end

local function visualizePath(path)
    if not _lineContainer then
        _lineContainer = sim.scene:createObject{
            type = 'marker',
            ['marker.type'] = 'lines',
            itemCnt = 99999,
            itemColor = sim.Color{0.2, 0.2, 0.2},
        }
    end
    _lineContainer:clearItems()
    local items = {}
    for i = 1, #path / 3 - 1 do
        local k = #items + 1
        items[k] = path[(i - 1) * 3 + 1]
        items[k + 1] = path[(i - 1) * 3 + 2]
        items[k + 2] = initPos[3]
        items[k + 3] = path[i * 3 + 1]
        items[k + 4] = path[i * 3 + 2]
        items[k + 5] = initPos[3]
    end
    _lineContainer:addItems(sim.Matrix(3, #items // 3, items,
        simEigen.dataOrder.columnMajor))
end

function sysCall_thread()
    maxDistance = 0.05 -- max allowed distance
    minDistance = 0.01 -- min allowed distance

    segContainer = sim.scene:createObject{
        type = 'marker',
        ['marker.type'] = 'lines',
        itemCnt = 99999,
        itemColor = sim.Color{1, 0, 0},
    }

    local robot = sim.self:getObject('..')
    local target = sim.scene:getObject('/GoalConfiguration')
    initPos = robot.worldPosition
    initOrient = robot.worldEulerAngles

    -- Old: createStateSpace('2d', pose2d, robot.handle, {-0.5,-0.5},
    -- {0.5,0.5}, 1) + setAlgorithm(RRTConnect).
    space = osim.Pose2DStateSpace('2d', robot,
        {-0.5, -0.5}, {0.5, 0.5}, true, 1.0, -1)
    local si = ob.SpaceInformation(space)

    collisionPairs = {sim.self:getObject('../start'), sim.handle.all}
    -- Old: simOMPL.setStateValidationCallback(omplTask, 'stateValidation')
    si:setStateValidityChecker(stateValidation)
    si:setup()

    local pd = ob.ProblemDefinition(si)
    pd:addStartState(space:readState())
    pd:setGoalState(space:readState(target))
    local planner = og.RRTConnect(si)
    planner:setProblemDefinition(pd)

    sim.self:setStepping(true)
    local solved = planner:solve(8.0)
    local path
    if solved then
        -- Match simOMPL.compute(omplTask, 8, -1, 800): simplifyMax +
        -- interpolate(800) + flat {x,y,yaw} states.
        local solution = pd:getSolutionPath()
        og.PathSimplifier(si, pd:getGoal()):simplifyMax(solution)
        solution:interpolate(800)
        path = {}
        for i = 0, solution:getStateCount() - 1 do
            local reals = solution:getState(i):getReals()
            path[#path + 1] = reals[1]
            path[#path + 1] = reals[2]
            path[#path + 1] = reals[3]
        end
    end

    if path then
        visualizePath(path)

        local pathObj = sim.Path(sim.Matrix(3, #path // 3, path,
            simEigen.dataOrder.columnMajor), {
            types = {'lin', 'lin', 'ang'},
            metric = {1, 1, 0.001},
            pathPoints = {type = 'linear'},
        })
        for x = 0, 1, 0.0025 do
            space:writeState(pathObj:getPoint(x):data())
            sim.self:step()
        end
    end

    sim.self:setStepping(false)
end
