-- Port of the embedded script in
-- scenes/pathPlanning/roadmapMultiquery.ttt to simOMPL-2.
--
-- Paste this into the "Script" object of /ompl (replacing the old simOMPL
-- script). A multi-query PRM roadmap is built once and queried alternately
-- from /start and /start2 to /goal; the checkbox toggles the roadmap display.
-- Each solution is simplified, interpolated to 100 states, drawn, and sampled
-- along to move /obj through the path.

local sim = require 'sim-2'
local simUI = require 'simUI'
local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local osim = ompl.sim

local ui

local searchTime = 4
local simplifyTime = 1
local interpolatedStateCount = 100
local roadmapCheckboxId = 2

-- Walk the object through 2001 samples of the path (the old script's
-- for i = 0, 1, 0.0005 loop).  The path is already interpolated by OMPL; sample
-- it by arc length using OMPL's state distance/interpolation.
local function moveObjectAlongPath(space, path)
    local states = {}
    for i = 0, path:getStateCount() - 1 do
        states[#states + 1] = path:getState(i)
    end
    if #states == 0 then return end

    local cumulative = {0}
    for i = 2, #states do
        cumulative[i] = cumulative[i - 1] + states[i - 1]:distance(states[i])
    end
    local total = cumulative[#states]

    local segment = 1
    for fraction = 0, 1, 0.0005 do
        local target = fraction * total
        while segment < #states and cumulative[segment + 1] < target do
            segment = segment + 1
        end
        local state
        if segment >= #states then
            state = states[#states]
        else
            local segmentLength = cumulative[segment + 1] - cumulative[segment]
            local u = segmentLength > 0 and
                (target - cumulative[segment]) / segmentLength or 0
            state = states[segment]:interpolate(states[segment + 1], u)
        end
        space:writeState(state)
    end
end

function sysCall_thread()
    ui = simUI.create[[<ui closeable="false" title="Roadmap" placement="relative" position="-10,100">
        <checkbox id="2" text="Display roadmap" />
    </ui>]]

    local obj = sim.scene:getObject('/obj')
    local start = sim.scene:getObject('/start')
    local start2 = sim.scene:getObject('/start2')
    local goal = sim.scene:getObject('/goal')
    local obstacles = sim.scene:getObject('/obstacles')

    -- Old pose3d state space bound to /obj, bounds {-3,-3,0}..{3,3,2}.
    local space = osim.Pose3DStateSpace('pose3d', obj,
        {-3, -3, 0}, {3, 3, 2}, true, 1.0, -1)
    local si = ob.SpaceInformation(space)
    -- Old collision pair {obj, obstacles}: apply the candidate pose to /obj
    -- and check it against the obstacle shape.  simOMPL-2 restores the bound
    -- /obj pose after each guarded OMPL call.
    si:setStateValidityChecker(function(state)
        space:writeState(state)
        return not obj:checkCollision(obstacles)
    end)
    si:setup()

    local pd = ob.ProblemDefinition(si)
    pd:setGoalState(space:readState(goal))
    pd:addStartState(space:readState(start))

    -- Old: setAlgorithm(task, simOMPL.Algorithm.PRM)
    local planner = og.PRM(si)
    planner:setProblemDefinition(pd)
    -- For a multi-query planner, call setup() once.  Each query below only
    -- updates the start state and clears the previous query/solution.
    planner:setup()

    while true do
        for i = 1, 2 do
            local showRoadmap = simUI.getCheckboxValue(ui, roadmapCheckboxId) > 0
            local thestart = i == 1 and start or start2

            -- Old simOMPL.setStartState() for a multi-query planner:
            -- clear the query, solution and old start states, then add the new
            -- start state while keeping the roadmap.
            planner:clearQuery()
            pd:clearSolutionPaths()
            pd:clearStartStates()
            pd:addStartState(space:readState(thestart))

            print('searching for solution to goal (from ' .. thestart:getName() .. ')...')
            local t0 = sim.app.systemTime
            if planner:solve(searchTime) then
                local solution = pd:getSolutionPath()
                og.PathSimplifier(si, pd:getGoal()):simplify(solution, simplifyTime)
                solution:interpolate(interpolatedStateCount)
                local elapsed = sim.app.systemTime - t0
                print('    found solution of length ' .. solution:getStateCount() ..
                    ' in ' .. string.format('%.3f', elapsed) .. ' seconds')

                local pathMarkers = osim.drawPath(solution, {
                    lineSize = 0.01,
                    color = {0, 0, 0},
                })
                local dataMarkers
                if showRoadmap then
                    dataMarkers = osim.drawPlannerData(planner:getPlannerData(), {
                        pointSize = 0.02,
                        lineSize = 0.01,
                        color = {0, 1, 0},
                        startColor = {0, 0, 0},
                        goalColor = {0, 0, 0},
                    })
                end

                moveObjectAlongPath(space, solution)

                osim.removeDrawingObjects(pathMarkers)
                if dataMarkers then osim.removeDrawingObjects(dataMarkers) end
            else
                print('    solution not found')
            end
        end
    end
end

function sysCall_cleanup()
    if ui then simUI.destroy(ui) end
end
