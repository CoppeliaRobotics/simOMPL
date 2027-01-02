-- Port of the embedded script in
-- scenes/pathPlanning/stateValidityCheckingResolution.ttt to simOMPL-2.
--
-- Paste this into the "Script" object of /OMPL (replacing the old simOMPL
-- script). The slider sets the state-validity checking resolution
-- (10^(-value/10)); Search plans a position3d path for /Obj with RRTConnect.
-- A custom validity callback logs every checked state as a red (collision) or
-- green (free) overlay point, and the object then follows the path.

local sim = require 'sim-2'
local simUI = require 'simUI'
local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local osim = ompl.sim

local ui, ids
local dwoColl, dwoNColl, pathMarkers
local Obj, Wall, Floor, Start, Goal
local res, path, task

local function lockUI(b)
    for _, w in pairs(ids) do simUI.setEnabled(ui, w, not b) end
end

local function search()
    dwoColl:clearItems()
    dwoNColl:clearItems()
    path = nil
    lockUI(true)
    sim.app:logInfo('Path planning task underway...')

    -- Old: createStateSpace('pose3d', position3d, Obj, {-1,-1,-0.25},
    -- {1,1,1}, 1) + setStateValidationCallback(task, 'stateVal').
    local space = osim.Position3DStateSpace('pose3d', Obj,
        {-1, -1, -0.25}, {1, 1, 1}, true, 1.0, -1)
    local si = ob.SpaceInformation(space)

    -- Default state validity checking: check collisions with /Wall and
    -- /Floor, and log every checked state as a point.  Old code used
    -- simOMPL.readState/writeState(task, ...) and sim.checkCollision; here the
    -- bound space provides the state I/O and the sim-2 shape methods return
    -- booleans.
    local function stateVal(state)
        local olds = space:readState()
        space:writeState(state)
        local ret = not Obj:checkCollision(Wall) and not Obj:checkCollision(Floor)
        local r = state:getReals()
        if ret then
            dwoNColl:addItems({r[1], r[2], r[3]})
        else
            dwoColl:addItems({r[1], r[2], r[3]})
        end
        space:writeState(olds)
        return ret
    end

    si:setStateValidityChecker(stateVal)
    si:setStateValidityCheckingResolution(res)
    si:setup()

    local pd = ob.ProblemDefinition(si)
    pd:addStartState(space:readState(Start))
    pd:setGoalState(space:readState(Goal))
    local planner = og.RRTConnect(si)
    planner:setProblemDefinition(pd)

    local solved = planner:solve(10.0)
    local solution
    if solved then
        -- Match simOMPL.compute(t, 10, -1, 150): simplifyMax +
        -- interpolate(150) + flat {x,y,z} states.
        solution = pd:getSolutionPath()
        og.PathSimplifier(si, pd:getGoal()):simplifyMax(solution)
        solution:interpolate(150)
        path = {}
        for i = 0, solution:getStateCount() - 1 do
            local r = solution:getState(i):getReals()
            path[#path + 1] = r[1]
            path[#path + 1] = r[2]
            path[#path + 1] = r[3]
        end
    end

    sim.app:logInfo('... done!')
    lockUI(false)
    if pathMarkers then
        osim.removeDrawingObjects(pathMarkers)
        pathMarkers = nil
    end
    if solution then
        pathMarkers = osim.drawPath(solution, {
            lineSize = 0.01,
            color = {0, 0, 0},
        })
    end
end

function searchClicked(uiHandle, widgetId)
    task = search
end

function updateResolution(uiHandle, widgetId, val)
    res = 10 ^ (-val / 10)
    simUI.setLabelText(uiHandle, ids.resLbl,
        string.format('%.5f (%.3f%%)', res, 100 * res))
end

function sysCall_thread()
    sim.self:setStepping(true)

    ids = {res = 10, resLbl = 11, btnSearch = 20}
    ui = simUI.create([[<ui title="OMPL" closeable="false" placement="relative" position="-10,100">
        <label text="State validity check resolution:" />
        <hslider id="]] .. ids.res .. [[" on-change="updateResolution" minimum="10" maximum="35" />
        <label id="]] .. ids.resLbl .. [[" />
        <button id="]] .. ids.btnSearch .. [[" text="Search" on-click="searchClicked" />
    </ui>]])
    simUI.setSliderValue(ui, ids.res, 15, false)
    updateResolution(ui, ids.res, 15)

    Floor = sim.scene:getObject('/Floor')
    Wall = sim.scene:getObject('/Wall')
    Obj = sim.scene:getObject('/Obj')
    Start = sim.scene:getObject('/Start')
    Goal = sim.scene:getObject('/Goal')

    -- Old drawing objects (points + overlay), now marker objects.
    dwoColl = sim.scene:createObject{
        type = 'marker',
        ['marker.type'] = 'points',
        overlay = true,
        itemSize = {0.01, 0.01, 0.01},
        itemCnt = 99999,
        itemColor = sim.Color{0.75, 0, 0},
    }
    dwoNColl = sim.scene:createObject{
        type = 'marker',
        ['marker.type'] = 'points',
        overlay = true,
        itemSize = {0.01, 0.01, 0.01},
        itemCnt = 99999,
        itemColor = sim.Color{0, 0.5, 0},
    }

    while true do
        if task then
            local t = task
            task = nil
            t()
        end
        if path then
            for i = 1, #path, 3 do
                Obj.worldPosition = {path[i], path[i + 1], path[i + 2]}
                sim.self:step()
            end
        end
        sim.self:step()
    end
end

function sysCall_cleanup()
    if ui then simUI.destroy(ui) end
end
