-- Port of the embedded script in
-- scenes/pathPlanning/mobileRobotPathPlanning.ttt to simOMPL-2.
--
-- Paste this into the "Script" object of /mobileRobot (replacing the old
-- simOMPL script). The mobile robot continuously replans a BiTRRT path to a
-- movable goal dummy, drives along it, and displays the planner's
-- collision-free nodes, the current path and the tracked path position.

local sim = require 'sim-2'
local simEigen = require 'simEigen'
local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local osim = ompl.sim

local robot, ref, frontRef, leftMotor, rightMotor, collVolume, goalDummy
local robotObstacles, collPairs
local ptCont, _lineContainer

local velocity = 180 * math.pi / 180
local searchRange = 5 -- i.e. +- in x and y
local searchDuration = 0.1 -- for each simulation pass, when searching
local displayCollisionFreeNodes = true
local showRealTarget = true
local showTrackPos = true
local clearanceRadius = 0.17

local prevTargetPosStable, prevTargetPos, prevTimeDiff

local function checkCollidesAt(pos)
    local tmp = collVolume.worldPosition
    collVolume.worldPosition = pos
    local r = collVolume:checkCollision(collPairs[2])
    collVolume.worldPosition = tmp
    return r
end

local function visualizeCollisionFreeNodes(states)
    if ptCont then
        ptCont:clearItems()
    else
        ptCont = sim.scene:createObject{
            type = 'marker',
            ['marker.type'] = 'spheres',
            itemSize = {0.05, 0.05, 0.05},
            itemCnt = 1000,
            itemColor = sim.Color{0, 1, 0},
        }
    end
    if states then
        local items = {}
        for i = 0, #states / 2 - 1, 1 do
            items[#items + 1] = states[2 * i + 1]
            items[#items + 1] = states[2 * i + 2]
            items[#items + 1] = 0.025
        end
        if #items > 0 then
            ptCont:addItems(sim.Matrix(3, #items // 3, items,
                simEigen.dataOrder.columnMajor))
        end
    end
end

local function getTargetPosition()
    -- we add some latency
    local p = sim.Vector(goalDummy.worldPosition:data())
    local t = sim.app.systemTime
    if prevTargetPosStable == nil then
        prevTargetPosStable = p
        prevTargetPos = p
        prevTimeDiff = t
    end
    if (prevTargetPos - p):norm() > 0.01 then
        prevTimeDiff = t
    end
    prevTargetPos = p
    if sim.app.systemTime - prevTimeDiff > 0.25 then
        prevTargetPosStable = p
    end
    return prevTargetPosStable:data()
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
    if path then
        local items = {}
        for i = 1, (#path / 2) - 1, 1 do
            items[#items + 1] = path[(i - 1) * 2 + 1]
            items[#items + 1] = path[(i - 1) * 2 + 2]
            items[#items + 1] = 0.001
            items[#items + 1] = path[i * 2 + 1]
            items[#items + 1] = path[i * 2 + 2]
            items[#items + 1] = 0.001
        end
        if #items > 0 then
            _lineContainer:addItems(sim.Matrix(3, #items // 3, items,
                simEigen.dataOrder.columnMajor))
        end
    end
end

-- Convert a PathGeometric to the flat x,y list used by the original script.
local function pathToFlat(path)
    local flat = {}
    for i = 0, path:getStateCount() - 1 do
        local reals = path:getState(i):getReals()
        flat[#flat + 1] = reals[1]
        flat[#flat + 1] = reals[2]
    end
    return flat
end

-- Equivalent of the old simOMPL.getPlannerData(): flat x,y coordinates of
-- all vertices in the current planner search tree.
local function plannerDataToFlat(planner)
    local data = planner:getPlannerData()
    local flat = {}
    for i = 0, data:numVertices() - 1 do
        local reals = data:getVertex(i):getState():getReals()
        flat[#flat + 1] = reals[1]
        flat[#flat + 1] = reals[2]
    end
    return flat
end

function sysCall_init()
    robot = sim.self:getObject('..')
    ref = sim.self:getObject('../ref')
    frontRef = sim.self:getObject('../frontRef')
    leftMotor = sim.self:getObject('../leftMotor')
    rightMotor = sim.self:getObject('../rightMotor')
    collVolume = sim.self:getObject('../coll')
    goalDummy = sim.self:getObject('../goalDummy')

    robotObstacles = sim.scene:createObject{type = 'collection'}
    robotObstacles:addItem(robot, {mode = 'all'})
    robotObstacles:removeItem(robot, {mode = 'tree'})

    collPairs = {collVolume, robotObstacles}

    goalDummy:setParent(nil, {mode = 'keepAbsolutePose'})

    collVolume.dimension = {clearanceRadius * 2, clearanceRadius * 2, 0.15}

    -- This scene's control loop advances the simulation explicitly with
    -- sim.self:step(), so run the whole script in stepping mode like the
    -- original. simOMPL-2 calls preserve this stepping level and still restore
    -- the bound scene state after each OMPL call; no manual yield handling is
    -- needed around them.
    sim.self:setStepping(true)
end

function sysCall_cleanup()
    if goalDummy and robot then
        goalDummy:setParent(robot, {mode = 'keepAbsolutePose'})
    end
end

function sysCall_thread()
    while true do
        -- Make sure the robot's collision volume doesn't start in a colliding state:
        while checkCollidesAt(ref.worldPosition) do
            local sp = sim.Vector(ref.worldPosition:data())
            local gp = sim.Vector(getTargetPosition())
            local dx = (gp - sp):normalized()
            local l = (gp - sp):norm()
            if l > 0.1 then
                sp = sp + dx * sim.scene.simulation.timeStep * velocity
            end
            sim.self:step()
        end

        local sp = sim.Vector(ref.worldPosition:data())
        local gp = sim.Vector(getTargetPosition())
        local ogp = sim.Vector(getTargetPosition())
        local l = (gp - sp):norm()
        local ngo
        local targetAdjusted = false

        -- Try to move the goal a bit if in a colliding state or not within reach:
        while l > 0.1 and (l > searchRange or checkCollidesAt(gp:data())) do
            local dx = (sp - gp):normalized()
            l = (gp - sp):norm()
            gp = gp + dx * 0.09
            if showRealTarget then
                targetAdjusted = true
            end
        end

        if targetAdjusted and showRealTarget then
            ngo = sim.scene:duplicateObjects({goalDummy}, {models = true})[1]
            local shapes = ngo:getDescendants()
            for k = 1, #shapes, 1 do
                if shapes[k].type == 'shape' then
                    shapes[k].applyColor.diffuse = {1, 0, 0}
                end
            end
            ngo.worldPosition = gp:data()
        end

        if l > 0.1 and not checkCollidesAt(gp:data()) then
            -- 2D world-frame planning space bound to the collision volume on
            -- the robot.  The old task's position2d state space, bounds,
            -- weight and default projection map directly to Position2DStateSpace.
            local space = osim.Position2DStateSpace('2d', collVolume,
                {sp[1] - searchRange, sp[2] - searchRange},
                {sp[1] + searchRange, sp[2] + searchRange},
                true, 1.0, -1)
            local si = ob.SpaceInformation(space)
            -- Fast scene-specific validity callback, equivalent to the old
            -- task's collision-pair check: apply the candidate x/y to the
            -- collision volume (keeping its z) and test it against the
            -- collection of all scene objects outside the robot tree.  The
            -- callback leaves the volume at the last checked position;
            -- simOMPL-2 restores the bound scene state when the guarded OMPL
            -- call (solve/simplify/check) returns.
            si:setStateValidityChecker(function(state)
                local reals = state:getReals()
                local current = collVolume.worldPosition
                collVolume.worldPosition = {reals[1], reals[2], current[3]}
                return not collVolume:checkCollision(robotObstacles)
            end)
            si:setStateValidityCheckingResolution(0.001)
            si:setup()

            local pd = ob.ProblemDefinition(si)
            pd:addStartState({sp[1], sp[2]})
            pd:setGoalState({gp[1], gp[2]})

            -- Old: simOMPL.setAlgorithm(task, simOMPL.Algorithm.BiTRRT)
            local planner = og.BiTRRT(si)
            planner:setProblemDefinition(pd)

            local path
            while path == nil do
                if planner:solve(searchDuration) then
                    sim.self:step()
                    -- getSolutionPath() returns a PathGeometric copy; the old
                    -- simOMPL.simplifyPath() simplified the task's solution in
                    -- place, so keep the simplified copy as our path.
                    local solution = pd:getSolutionPath()
                    og.PathSimplifier(si, pd:getGoal()):simplify(
                        solution, searchDuration)
                    sim.self:step()
                    path = pathToFlat(solution)
                    visualizePath(path)
                end

                if displayCollisionFreeNodes then
                    local states = plannerDataToFlat(planner)
                    visualizeCollisionFreeNodes(states)
                end

                sim.self:step()

                local gp2 = sim.Vector(getTargetPosition())
                local dl = (gp2 - ogp):norm()
                if dl > 0.1 then -- the goal was moved
                    break
                end
            end

            if path then
                local path3 = {}
                for k = 0, #path / 2 - 1, 1 do
                    path3[#path3 + 1] = path[2 * k + 1]
                    path3[#path3 + 1] = path[2 * k + 2]
                    path3[#path3 + 1] = 0.0
                end

                local pathObj = sim.Path(
                    sim.Matrix(3, #path3 // 3, path3, simEigen.dataOrder.columnMajor),
                    {pathPoints = {type = 'linear'}})
                local pathLen = pathObj:data().pathPoints.pathLength

                local trackPosCont
                if showTrackPos then
                    trackPosCont = sim.scene:createObject{
                        type = 'marker',
                        ['marker.type'] = 'spheres',
                        cyclic = true,
                        itemSize = {0.02, 0.02, 0.02},
                        itemCnt = 1,
                        itemColor = sim.Color{1, 0, 1},
                    }
                end

                local prevL = 0
                while true do
                    local _, t = pathObj:closest(sim.Vector(frontRef.worldPosition:data()))
                    local l2 = t * pathLen
                    if l2 <= prevL then
                        l2 = l2 + pathLen / 200
                    end
                    prevL = l2

                    local p = pathObj:getPoint(l2 / pathLen):data()

                    if trackPosCont then
                        trackPosCont:addItems(
                            sim.Matrix(3, 1, p, simEigen.dataOrder.columnMajor))
                    end

                    -- Actuate the wheels to drive towards the point p (tracked point):
                    -- Compute point p relative to the robot's frame:
                    local pRel = ref.worldPose:inv() * sim.Vector{p[1], p[2], p[3]}

                    -- Get an angle from it:
                    local angle = math.atan2(pRel[2], pRel[1])

                    -- Compute left and right rel. velocities:
                    local leftV = 1.0
                    local rightV = 1.0
                    if angle > 0.0 then
                        leftV = 1 - 4 * angle / math.pi
                        if leftV < -1 then
                            leftV = -1
                        end
                    else
                        rightV = 1 + 4 * angle / math.pi
                        if rightV < -1 then
                            rightV = -1
                        end
                    end

                    leftMotor.targetVelocity = leftV * velocity
                    rightMotor.targetVelocity = rightV * velocity

                    sim.self:step()

                    local gp2 = sim.Vector(getTargetPosition())
                    local dl = (gp2 - ogp):norm()
                    if dl > 0.1 then
                        break
                    end

                    local pp = sim.Vector(ref.worldPosition:data())
                    local dl2 = (gp2 - pp):norm()
                    if dl2 < 0.05 then
                        break
                    end
                end

                if trackPosCont then
                    trackPosCont:remove()
                end
            end

            visualizePath()
            visualizeCollisionFreeNodes()

            leftMotor.targetVelocity = 0.0
            rightMotor.targetVelocity = 0.0
        end

        if ngo then
            ngo:removeModel()
        end

        sim.self:step()
    end
end
