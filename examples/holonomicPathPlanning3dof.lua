-- Port of the embedded script in
-- scenes/pathPlanning/holonomicPathPlanning3dof.ttt to simOMPL-2.
--
-- Paste this into the "Script" object of /StartConfiguration (replacing the
-- old simOMPL script). The robot is the parent /StartConfiguration dummy and
-- /StartConfiguration/start is its collidable shape.

local sim = require 'sim-2'
local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local osim = ompl.sim

local _lineContainer

local function visualizePath(path, z)
    if not _lineContainer then
        _lineContainer = sim.scene:createObject{
            type = 'marker',
            ['marker.type'] = 'lines',
            itemCnt = 99999,
            itemColor = sim.Color{0.2, 0.2, 0.2},
        }
    end
    _lineContainer:clearItems()
    if path then
        -- Line items need a 3 x 2n column-wise matrix: one column per
        -- segment endpoint, in endpoint order.
        local points = {}
        local previous
        for i = 0, path:getStateCount() - 1 do
            local reals = path:getState(i):getReals()
            local current = {reals[1], reals[2], z}
            if previous then
                points[#points + 1] = previous
                points[#points + 1] = current
            end
            previous = current
        end
        if #points > 0 then
            _lineContainer:addItems(sim.Matrix(points).T)
        end
    end
end

function sysCall_thread()
    local robot = sim.self:getObject('..')
    local target = sim.scene:getObject('/GoalConfiguration')
    local startShape = sim.self:getObject('../start')

    local initPos = robot.position
    local initOrient = robot.eulerAngles
    local initZ = initPos[3]
    local initRoll = initOrient[1]
    local initPitch = initOrient[2]

    -- Fast validity test for this planar scene. The original task checked
    -- "start" against sim.handle.all. In sim-2, checkCollision() without an
    -- argument checks all collidable objects, so no pairs are needed.
    -- This avoids saving/restoring the scene on every OMPL sample, which is
    -- important because collision checks now run in Lua.
    local function stateIsValid(state)
        local r = state:getReals()
        robot.position = {r[1], r[2], initZ}
        robot.eulerAngles = {initRoll, initPitch, r[3]}
        return not startShape:checkCollision()
    end

    -- Pose 2D state space: x, y and yaw, bound to the start configuration.
    local space = osim.Pose2DStateSpace(
        '2d', robot, {-0.5, -0.5}, {0.5, 0.5}, true, 1.0, -1)
    local si = ob.SpaceInformation(space)
    si:setStateValidityChecker(stateIsValid)
    si:setStateValidityCheckingResolution(0.01)
    si:setup()

    local pd = ob.ProblemDefinition(si)
    local startState = space:readState()
    pd:addStartState(startState)
    pd:setGoalState(space:readState(target))

    local planner = og.RRTConnect(si)
    planner:setProblemDefinition(pd)

    -- simOMPL-2 wraps all callback-invoking OMPL methods and state I/O in
    -- stepping mode automatically and restores the bound scene state after
    -- each call, so no manual stepping or pose restoration is needed.
    -- Collision checking runs in Lua, so allow more time than the old C++
    -- implementation's 4 seconds.
    local solved, status = planner:solve(12.0)
    local path
    if solved then
        path = pd:getSolutionPath()
        -- Match simOMPL.compute(task, 4, -1, 800): simplifyMax + interpolate(800).
        og.PathSimplifier(si, pd:getGoal()):simplifyMax(path)
        path:interpolate(800)
    end

    if pd:hasApproximateSolution() then
        print('Did not find an exact solution!')
    end

    -- Replay the path until the simulation is stopped (as in the original
    -- script). For a single playback, use "for _ = 1, 1 do" instead of
    -- "while path do".
    while path do
        visualizePath(path, initPos[3])

        local running = true
        -- Simply jump through the path points, no interpolation here:
        for i = 0, path:getStateCount() - 1 do
            local reals = path:getState(i):getReals()
            robot.position = {reals[1], reals[2], initPos[3]}
            robot.eulerAngles = {initOrient[1], initOrient[2], reals[3]}
            -- step() returns false when the simulation has been stopped.
            if sim.self:step() == false then
                running = false
                break
            end
        end
        if not running then break end
    end
end
