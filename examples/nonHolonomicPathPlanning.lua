-- Port of the embedded script in
-- scenes/pathPlanning/nonHolonomicPathPlanning.ttt to simOMPL-2.
--
-- Paste this into the "Script" object of /OMPL (replacing the old simOMPL
-- script). The OMPL dialog lets you search for a Dubins path with RRT
-- (forward-only or forward/backward depending on the checkbox), show it as a
-- line marker, and replay the 150 interpolated path states on the car.

local sim = require 'sim-2'
local simUI = require 'simUI'
local simEigen = require 'simEigen'
local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local osim = ompl.sim

local robot, target, car
local initialPosition, initialOrientation
local lineContainer, ui, id
local pendingTask, path

local searchTime = 10
local pathStateCount = 150

local function writeState(s, off)
    local i = (off or 1) - 1
    robot.worldPosition = {s[1 + i], s[2 + i], initialPosition[3]}
    robot.worldEulerAngles = {initialOrientation[1], initialOrientation[2], s[3 + i]}
end

local function pathToFlat(p)
    local flat = {}
    for i = 0, p:getStateCount() - 1 do
        local reals = p:getState(i):getReals()
        flat[#flat + 1] = reals[1]
        flat[#flat + 1] = reals[2]
        flat[#flat + 1] = reals[3]
    end
    return flat
end

local function lockUI(b)
    for _, w in pairs(id) do simUI.setEnabled(ui, w, not b) end
end

local function search()
    lockUI(true)
    lineContainer:clearItems()
    sim.self:step()
    sim.app:logInfo('Path planning task underway...')

    local symmetric = simUI.getCheckboxValue(ui, id.chkFB) > 0
    -- Old: createStateSpace('2d', dubins, robot.handle, {-0.5,-0.5},
    -- {0.5,0.5}, 1) + setDubinsParams(space, 0.05, symmetric).
    local space = osim.DubinsStateSpace('2d', robot,
        {-0.5, -0.5}, {0.5, 0.5}, true, 1.0, -1, 0.05, symmetric)
    local si = ob.SpaceInformation(space)
    -- Fast scene-specific validity callback equivalent to the old
    -- {Car, sim.handle.all} collision pair: apply the candidate pose to
    -- /StartConfiguration (the Car child follows) and check Car against all
    -- collidable objects.  The callback leaves the scene at the last checked
    -- pose; simOMPL-2 restores the bound scene state after each guarded OMPL
    -- call.
    si:setStateValidityChecker(function(state)
        writeState(state:getReals(), 1)
        return not car:checkCollision()
    end)
    si:setStateValidityCheckingResolution(0.002)
    si:setup()

    local pd = ob.ProblemDefinition(si)
    pd:addStartState(space:readState())       -- /StartConfiguration pose
    pd:setGoalState(space:readState(target))  -- /GoalConfiguration pose

    -- Old: simOMPL.setAlgorithm(task, simOMPL.Algorithm.RRT)
    local planner = og.RRT(si)
    planner:setProblemDefinition(pd)

    path = nil
    if planner:solve(searchTime) then
        -- Match simOMPL.compute(task, 10, -1, 150): simplifyMax, then
        -- interpolate to 150 states before reading the path.
        local solution = pd:getSolutionPath()
        og.PathSimplifier(si, pd:getGoal()):simplifyMax(solution)
        solution:interpolate(pathStateCount)
        path = pathToFlat(solution)
    end
    sim.app:logInfo('... done!')

    if path then
        local items = {}
        local stateCount = #path / 3
        for i = 1, stateCount - 1 do
            local a = (i - 1) * 3
            local b = i * 3
            local k = #items + 1
            items[k] = path[a + 1]
            items[k + 1] = path[a + 2]
            items[k + 2] = initialPosition[3]
            items[k + 3] = path[b + 1]
            items[k + 4] = path[b + 2]
            items[k + 5] = initialPosition[3]
        end
        if #items > 0 then
            lineContainer:addItems(sim.Matrix(3, #items // 3, items,
                simEigen.dataOrder.columnMajor))
        end
    end

    lockUI(false)
    simUI.setEnabled(ui, id.btnFollow, path ~= nil)
end

local function follow()
    lockUI(true)
    if path then
        for i = 1, #path - 3, 3 do
            writeState(path, i)
            sim.self:step()
        end
        writeState(path, 1)
    end
    lockUI(false)
end

function searchClicked(uiHandle, widgetId)
    pendingTask = search
end

function followClicked(uiHandle, widgetId)
    pendingTask = follow
end

function sysCall_thread()
    sim.self:setStepping(true)

    id = {chkFB = 5, btnSearch = 10, btnFollow = 20}
    ui = simUI.create([[<ui title="OMPL" closeable="false" placement="relative" position="-10,100">
        <checkbox id="]] .. id.chkFB .. [[" text="Forward/backward" />
        <button id="]] .. id.btnSearch .. [[" text="Search path" on-click="searchClicked" />
        <button id="]] .. id.btnFollow .. [[" text="Follow path" on-click="followClicked" enabled="false" />
    </ui>]])

    robot = sim.self:getObject('/StartConfiguration')
    target = sim.scene:getObject('/GoalConfiguration')
    car = sim.scene:getObject('/Car')
    initialPosition = robot.worldPosition
    initialOrientation = robot.worldEulerAngles

    lineContainer = sim.scene:createObject{
        type = 'marker',
        ['marker.type'] = 'lines',
        itemCnt = 99999,
        itemColor = sim.Color{0.2, 0.2, 0.2},
    }

    while true do
        if pendingTask then
            local t = pendingTask
            pendingTask = nil
            t()
        end
        sim.self:step()
    end
end

function sysCall_cleanup()
    if ui then simUI.destroy(ui) end
end
