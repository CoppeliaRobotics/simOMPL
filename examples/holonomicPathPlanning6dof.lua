-- Port of the embedded script in
-- scenes/pathPlanning/holonomicPathPlanning6dof.ttt to simOMPL-2.
--
-- Paste this into the "Script" object of /Start (replacing the old simOMPL
-- script). The robot is the parent /Start dummy and /Start/start is its
-- collidable shape; the goal is the /End dummy.

local sim = require 'sim-2'
local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local osim = ompl.sim

function sysCall_thread()
    local robot = sim.self:getObject('..')
    local target = sim.scene:getObject('/End')
    local startShape = sim.self:getObject('../start')

    -- Fast validity test for this scene. checkCollision() without an argument
    -- checks all collidable objects, equivalent to the old sim.handle.all
    -- collision pair. Yield handling around OMPL's C++ callbacks is done by
    -- the simOMPL-2 compatibility layer.
    local function stateIsValid(state)
        local r = state:getReals()
        robot.position = {r[1], r[2], r[3]}
        robot.quaternion = {r[4], r[5], r[6], r[7]}
        return not startShape:checkCollision()
    end

    -- Pose 3D state space: x, y, z and quaternion (qx, qy, qz, qw).
    local space = osim.Pose3DStateSpace(
        '6d', robot, {-1, -0.5, 0}, {1, 0.5, 1}, true, 1.0, -1)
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
    local solved, status = planner:solve(20.0)
    local path
    if solved then
        path = pd:getSolutionPath()
        -- Match simOMPL.compute(task, 20, -1, 200): simplifyMax + interpolate(200).
        og.PathSimplifier(si, pd:getGoal()):simplifyMax(path)
        path:interpolate(200)
    end

    if not solved then
        print('simOMPL-2: no solution found')
    elseif pd:hasApproximateSolution() then
        print('Did not find an exact solution!')
    end

    -- Replay the path until the simulation is stopped. For a single playback,
    -- use "for _ = 1, 1 do" instead of "while path do".
    while path do
        local running = true
        -- Simply jump through the path points, no interpolation here:
        for i = 0, path:getStateCount() - 1 do
            local reals = path:getState(i):getReals()
            robot.position = {reals[1], reals[2], reals[3]}
            robot.quaternion = {reals[4], reals[5], reals[6], reals[7]}
            -- step() returns false when the simulation has been stopped.
            if sim.self:step() == false then
                running = false
                break
            end
        end
        if not running then break end
    end
end
