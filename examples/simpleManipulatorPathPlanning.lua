-- Port of the embedded script in
-- scenes/pathPlanning/simpleManipulatorPathPlanning.ttt to simOMPL-2.
--
-- Paste this into the "Script" object of /UR5 (replacing the old simOMPL
-- script). The pick/drop, IK, trajectory-generation and gripper logic is
-- unchanged; only the joint-space path planner calls use simOMPL-2.

local sim = require 'sim-2'

local simIK = require 'simIK-2'
local ompl = require 'simOMPL-2'
local ob = ompl.base
local og = ompl.geometric
local osim = ompl.sim
local simEigen = require 'simEigen'

-- ---------------------------------------------------------------------------
-- Tuning (this scene is dominated by planning time; these budgets keep it
-- responsive without changing the result)
-- ---------------------------------------------------------------------------
local CFG = {
    pathPlanningMaxTime = 1.5,               -- OMPL time budget per path search
    pathPlanningMaxSimplificationTime = 0.4, -- OMPL path simplification budget
    findConfigsMaxTime = 0.8,                -- IK config search budget
    findConfigsMaxCount = 10,                 -- stop as soon as we have that many
    findConfigsMaxDist = 0.05,
    findConfigsPerturbation = 0.6,               -- max tip-target distance for a config
}

-- One IK environment, created once and reused for everything. All the IK work
-- (config search, path generation, motions) happens in the IK world; the scene
-- is only touched when a result is needed there.
local ik, ikGroup, ikElement, ikJoints

local function setupIk()
    ik = simIK.IK()
    ikGroup = ik:createGroup()
    ikElement = ikGroup:addElementFromScene(params.robotBase, params.robotTip, params.robotTarget,
        simIK.constraint.pose)
    ikJoints = {}
    for i = 1, #params.joints do
        ikJoints[i] = ik.jointMap[params.jointHandles[i]]
        assert(ikJoints[i] ~= nil, 'joint not part of the IK element')
    end
    ik:syncFromScene()
end

local function ikConfig()
    local c = {}
    for i = 1, #ikJoints do
        local joint = ikJoints[i]
        local v = joint.jointPosition
        -- keep the configuration inside the joint's range: the IK world does
        -- not clamp it, but the scene joints (and OMPL) do
        local b = joint.bounds
        if b and #b == 2 then
            if v < b[1] then
                v = b[1]
            elseif v > b[2] then
                v = b[2]
            end
        end
        c[i] = v
    end
    return c
end

local function setIkConfig(c)
    for i = 1, #ikJoints do
        ikJoints[i].jointPosition = c[i]
    end
end

-- distance and rotation angle between two poses
local function poseMetrics(p1, p2)
    local d = (p2.t - p1.t):norm()
    local q1, q2 = p1.q:data(), p2.q:data()
    local dot = math.abs(q1[1] * q2[1] + q1[2] * q2[2] + q1[3] * q2[3] + q1[4] * q2[4])
    dot = math.min(1.0, math.max(-1.0, dot))
    return d, 2.0 * math.acos(dot)
end

local function shapesInTree(root)
    local out = {}
    if root.type == 'shape' then out[#out + 1] = root end
    local descendants = root:getDescendants()
    for i = 1, #descendants do
        if descendants[i].type == 'shape' then
            out[#out + 1] = descendants[i]
        end
    end
    return out
end

function setGripperData(open, velocity, force)
    velocity = velocity or 0.11
    force = force or 20
    if not open then
        velocity = -velocity
    end
    params.gripper.customData.activity = {velocity = velocity, force = force}
end

-- Pose motion executed through simIK-2: the tip is driven along a smooth
-- (smoothstep) interpolation between its current pose and the target pose.
function moveToPose(targetPose)
    local startPose = params.robotTip:getPose()
    local dist, ang = poseMetrics(startPose, targetPose)
    local duration = math.max(dist / params.ikMaxVel[1], ang / params.ikMaxVel[4], 0.05)

    local t0 = sim.scene.simulation.time
    while true do
        local s = math.min(1.0, (sim.scene.simulation.time - t0) / duration)
        local e = s * s * (3.0 - 2.0 * s) -- smooth acceleration/deceleration
        local p = startPose:interp(e, targetPose)
        ikElement.target:setPose(p)
        ikGroup:solve({syncWorlds = true})
        params.robotTarget:setPose(p) -- keep the scene target in sync for visual feedback
        if s >= 1.0 then
            break
        end
        sim.self:step()
    end
end

function collides(configs)
    -- checks if the configs are related to a collision with the environment or self-collision
    local retVal = false
    local bufferedConfig = getConfig()
    for i = 1, #configs do
        setConfig(configs[i])
        if params.robotCollection:checkCollision(sim.handle.all) then
            retVal = true
            break
        end
        if params.robotCollection:checkCollision(params.robotCollection) then
            retVal = true
            break
        end
    end
    setConfig(bufferedConfig)
    return retVal
end

-- Cartesian path from a given start pose to the current IK target, in the IK
-- world (no scene interaction). Returns nil if any IK step fails.
local function generateIkPath(startPose, ptCnt)
    local goalPose = ikElement.target:getPose()
    local path = {}
    for j = 1, ptCnt do
        local t = (j - 1) / (ptCnt - 1)
        ikElement.target:setPose(startPose:interp(t, goalPose))
        if not ikGroup:solve({syncWorlds = false}) then
            return nil
        end
        path[#path + 1] = ikConfig()
    end
    return path
end

function selectOneValidConfig(configs, approachIkTr, withdrawIkTr)
    local retVal, passiveVizShape
    local validConfigs = {}
    local bufferedConfig = getConfig()
    for i = 1, #configs do
        local target = configs[i]
        if not collides({target}) then
            setConfig(target)

            -- if there is an approach ik transformation, check if it is valid:
            if approachIkTr then
                local pose = params.robotTip:getPose() -- scene pose, i.e. the pose at this config
                local approachPose = pose * approachIkTr
                setIkConfig(target)
                ikElement.target:setPose(approachPose)

                local path = generateIkPath(pose, 8)
                if path then
                    if collides(path) then
                        target = nil
                    else
                        -- if there is a withdraw ik transformation, check if it is valid:
                        if withdrawIkTr then
                            local withdrawPose = approachPose * withdrawIkTr
                            ikElement.target:setPose(withdrawPose)
                            local path2 = generateIkPath(approachPose, 8)
                            if path2 then
                                if collides(path2) then
                                    target = nil
                                end
                            else
                                target = nil
                            end
                        end
                    end
                else
                    target = nil
                end
            end

            if target then
                validConfigs[#validConfigs + 1] = target

                if not passiveVizShape then
                    local list = shapesInTree(params.robotBase)
                    local visible = {}
                    for j = 1, #list do
                        if list[j].visible then
                            visible[#visible + 1] = list[j]
                        end
                    end
                    local copies = sim.scene:duplicateObjects(visible)
                    passiveVizShape = sim.scene:mergeShapes(copies)
                    passiveVizShape.dynamics.respondable = false
                    passiveVizShape.dynamics.dynamic = false
                    passiveVizShape.collidable = false
                    passiveVizShape.measurable = false
                    passiveVizShape.detectable = false
                    local meshes = passiveVizShape.meshes
                    meshes[1].color.diffuse = {1, 0, 0}
                    passiveVizShape.name = 'passiveVisualizationShape'
                end
            end
        end
    end
    setConfig(bufferedConfig)
    retVal = validConfigs[1]
    return retVal, passiveVizShape, validConfigs
end

function setConfig(c)
    for i = 1, #params.joints do
        params.joints[i].joint.position = c[i]
    end
end

function setTargetConfig(c)
    for i = 1, #params.joints do
        params.joints[i].targetPosition = c[i]
    end
end

function getConfig()
    local c = {}
    for i = 1, #params.joints do
        c[i] = params.joints[i].joint.position
    end
    return c
end

-- Looks for configurations that place the tip at the given pose. The search
-- runs entirely in the IK world (random restarts + solve), so no scene state
-- is written until a candidate is accepted.
function findConfigs(pose)
    local configs = {}
    ikElement.target:setPose(pose)
    local startTime = sim.app.systemTime
    local current = getConfig()
    while sim.app.systemTime - startTime < CFG.findConfigsMaxTime do
        -- mostly search around the current configuration: those solutions are
        -- close by and therefore easy to reach for the motion planner; now and
        -- then try a fully random one, in case the local basin is blocked
        local local_ = math.random() > 0.2
        for i = 1, #ikJoints do
            if local_ then
                ikJoints[i].jointPosition = current[i] + (math.random() * 2.0 - 1.0) * CFG.findConfigsPerturbation
            else
                ikJoints[i].jointPosition = (math.random() * 2.0 - 1.0) * math.pi
            end
        end
        if ikGroup:solve({syncWorlds = false}) then
            local tipPose = ikElement.tip:getPose()
            local targetPose = ikElement.target:getPose()
            local d = (tipPose.t - targetPose.t):norm()
            if d <= CFG.findConfigsMaxDist then
                local c = ikConfig()
                local isNew = true
                for k = 1, #configs do
                    local same = true
                    for j = 1, #c do
                        if math.abs(configs[k][j] - c[j]) >= 0.2 then
                            same = false
                            break
                        end
                    end
                    if same then
                        isNew = false
                        break
                    end
                end
                if isNew then
                    configs[#configs + 1] = c
                    if #configs >= CFG.findConfigsMaxCount then
                        break
                    end
                end
            end
        end
    end
    -- closest configuration first: cheaper to reach and far more likely to be
    -- reachable by the motion planner
    local current = getConfig()
    local function distanceToCurrent(c)
        local d = 0.0
        for j = 1, #c do
            local e = math.abs(c[j] - current[j])
            if e > d then
                d = e
            end
        end
        return d
    end
    table.sort(configs, function(a, b) return distanceToCurrent(a) < distanceToCurrent(b) end)
    return configs
end

function findPath(config)
    local useForProjection = {}
    for i = 1, #params.joints do
        useForProjection[i] = (i <= 3)
    end

    local retVal
    -- RRTstar gives better paths but spends its whole budget; RRTConnect is the
    -- fallback for the cases where no exact solution came out of it
    local attempts = {
        {algo = params.pathPlanningAlgo, budget = CFG.pathPlanningMaxTime},
        {algo = og.RRTConnect, budget = CFG.pathPlanningMaxTime},
        {algo = og.RRTConnect, budget = CFG.pathPlanningMaxTime * 2.0},
    }
    for attempt = 1, #attempts do
        -- Old: createTask + setAlgorithm + setStateSpaceForJoints. The joint
        -- state space is bound to the six scene joints in the same order.
        local space = osim.StateSpaceForJoints(params.jointHandles, useForProjection)
        local si = ob.SpaceInformation(space)
        -- Same collision pairs as the old task: the robot collection against
        -- all collidable objects, plus collection self-collision. The callback
        -- applies the joint state through the script's setConfig(); simOMPL-2
        -- restores the bound joint state after each guarded OMPL call.
        si:setStateValidityChecker(function(state)
            setConfig(state:getReals())
            if params.robotCollection:checkCollision(sim.handle.all) then
                return false
            end
            if params.robotCollection:checkCollision(params.robotCollection) then
                return false
            end
            return true
        end)
        si:setup()

        local pd = ob.ProblemDefinition(si)
        pd:addStartState(getConfig())
        pd:setGoalState(config)

        -- Old: setAlgorithm + setup(task) + solve(task, budget).
        local planner = attempts[attempt].algo(si)
        planner:setProblemDefinition(pd)
        planner:setup()

        local solved, status = planner:solve(attempts[attempt].budget)
        if solved and status:isExact() then
            -- Old: simplifyPath(task, budget) + getPath(task). Simplify the
            -- solution copy and return flat 6-value joint states, as expected
            -- by followPath().
            local solution = pd:getSolutionPath()
            og.PathSimplifier(si, pd:getGoal()):simplify(
                solution, CFG.pathPlanningMaxSimplificationTime)
            local flat = {}
            for i = 0, solution:getStateCount() - 1 do
                local reals = solution:getState(i):getReals()
                for j = 1, #reals do
                    flat[#flat + 1] = reals[j]
                end
            end
            retVal = flat
        end
        if retVal then
            break
        end
    end
    return retVal
end

-- one trajectory generator for the whole scene (creating a new one per call
-- respawns a Python subprocess each time)
local trajGen

function followPath(path)
    local n = #path // 6

    -- parameterization of the path: distance along the path for each path point
    local pathObj = sim.Path(sim.Matrix(6, n, path, simEigen.dataOrder.columnMajor), {
        ctrlPoints = {duplicateThreshold = 0, linearityTolerance = 0},
        pathPoints = {type = 'linear'},
    })
    local pathLengths = pathObj:data().ctrlPoints.distancesAlongPath

    if not trajGen then
        trajGen = sim.TimeOptimalTrajectory()
    end
    local points, times = trajGen:generate{
        path = sim.Matrix(6, n, path, simEigen.dataOrder.columnMajor),
        pathLengths = sim.Matrix(#pathLengths, 1, pathLengths),
        maxVel = sim.Matrix(6, 1, params.fkMaxVel),
        maxAccel = sim.Matrix(6, 1, params.fkMaxAccel),
        samples = 1000,
        boundaryCondition = 'not-a-knot',
    }

    local timesData = times:data()
    local totalTime = timesData[#timesData]
    local trajPath = sim.Path(points, {pathPoints = {type = 'linear'}})
    local options = {pathPoints = points, distancesAlongPath = timesData}

    local st = sim.scene.simulation.time
    local dt = 0
    while dt < totalTime do
        setTargetConfig(trajPath:getPoint(dt / totalTime, options):data())
        sim.self:step()
        dt = sim.scene.simulation.time - st
    end
    setTargetConfig(trajPath:getPoint(1.0, options):data())
end

function sysCall_thread()
    sim.self:setStepping(true)

    -- Prepare some values/parameters:
    params = {}
    params.joints = {}
    params.jointHandles = {}
    for i = 1, 6 do
        local j = sim.self:getObject('../joint', {index = i - 1})
        params.joints[i] = j
        params.jointHandles[i] = j.handle
    end

    params.gripperSensor = sim.self:getObject('../attachProxSensor')
    params.robotTip = sim.self:getObject('../tip')
    params.robotTarget = sim.self:getObject('../target')
    params.robotBase = sim.self:getObject('..')
    params.gripper = sim.self:getObject('../RG2')
    params.conveyorSensor = sim.scene:getObject('/conveyor/_sensor')

    params.robotCollection = sim.scene:createObject{type = 'collection'}
    params.robotCollection:addItem(params.robotBase, {mode = 'tree'})

    params.pathPlanningAlgo = og.RRTstar

    -- IK motions:
    params.ikMaxVel = {0.4, 0.4, 0.4, 1.8}
    params.ikMaxAccel = {0.8, 0.8, 0.8, 0.9}
    params.ikMaxJerk = {0.6, 0.6, 0.6, 0.8}

    setupIk()

    local dropPoses = {}
    for i = 1, 4 do
        dropPoses[i] = sim.scene:getObject('/dropPose' .. i):getPose()
    end

    -- FK motions:
    local fkVel = 180
    local fkAccel = 40
    local fkJerk = 80
    params.fkMaxVel = {fkVel * math.pi / 180, fkVel * math.pi / 180, fkVel * math.pi / 180,
                       fkVel * math.pi / 180, fkVel * math.pi / 180, fkVel * math.pi / 180}
    params.fkMaxAccel = {fkAccel * math.pi / 180, fkAccel * math.pi / 180, fkAccel * math.pi / 180,
                         fkAccel * math.pi / 180, fkAccel * math.pi / 180, fkAccel * math.pi / 180}
    params.fkMaxJerk = {fkJerk * math.pi / 180, fkJerk * math.pi / 180, fkJerk * math.pi / 180,
                        fkJerk * math.pi / 180, fkJerk * math.pi / 180, fkJerk * math.pi / 180}

    local initConf = getConfig()
    local dropIndex = 1
    local pickPose = sim.scene:getObject('/pickPose'):getPose()
    local droppedPartsCnt = 0

    setGripperData(true)
    sim.self:wait(1.0) -- wait a bit until the gripper is fully open

    while params.conveyorSensor:checkSensor() do
        local cube = pickPart(pickPose, {-0.105, 0, 0, 0, 0, 0, 1}, {0.105, 0, -0.1, 0, 0, 0, 1})

        local dropPose = dropPoses[dropIndex]
        local pose = dropPose:copy()
        local dropApproachIkTr = {-0.18 + 0.05 * (droppedPartsCnt // 2), 0, 0, 0, 0, 0, 1}
        dropPart(cube, pose, dropApproachIkTr)

        dropIndex = dropIndex + 1
        if dropIndex > 4 then
            dropIndex = 1
        end
        droppedPartsCnt = droppedPartsCnt + 1
    end

    local pathBackHome = findPath(initConf)
    if pathBackHome then
        print('Found a path from the current config back to the home config!')
        followPath(pathBackHome)
    else
        error('Failed finding a path from the current config back to the home config. Try increasing the search times.')
    end

    sim.scene.simulation:stop()
end

function sysCall_cleanup()
    if trajGen then
        trajGen:remove()
        trajGen = nil
    end
    if ik then
        ik:remove()
        ik = nil
    end
end

function pickPart(pickPose, approachIkTr, withdrawIkTr)
    local configs = findConfigs(pickPose)
    if #configs > 0 then
        print(string.format('Found %i different configs corresponding to the desired pick pose. Now selecting an appropriate valid config...', #configs))
        local pickConfig, passiveVizShape, validConfigs = selectOneValidConfig(configs, approachIkTr, withdrawIkTr)
        sim.self:step() -- to make the passiveVizShape immediately visible

        -- try the valid configurations, closest first, until one is reachable
        local path
        for i = 1, #validConfigs do
            path = findPath(validConfigs[i])
            if path then
                pickConfig = validConfigs[i]
                break
            end
        end
        if path then
            print('Selected following pick config: ', (sim.Vector(pickConfig) * 180.0 / math.pi):data())
            print('Found a path from the current config to the pick config!')
            followPath(path)
            if passiveVizShape then
                passiveVizShape:remove()
            end
        else
            error('Failed finding a path from the current config to the pick config. Try increasing the search times.')
        end

        local pose = params.robotTip:getPose()
        pose = pose * approachIkTr
        moveToPose(pose) -- move towards object to pick via IK

        setGripperData(false)
        sim.self:wait(0.5)

        local res, dist, pt, cube = params.gripperSensor:checkSensor()
        if cube then
            cube:setParent(params.gripper, {mode = 'keepRelativePose'})
            cube:setIntProperty('collectionSelfCollisionIndicator', 10) -- so that the cube doesn't generate a robot-self collision between gripper parts and cube
        end

        pose = params.robotTip:getPose()
        pose = pose * withdrawIkTr
        moveToPose(pose) -- move back and lift object via IK

        return cube
    else
        error('Failed finding a config corresponding to the desired pick pose.')
    end
end

function dropPart(cube, dropPose, approachIkTr)
    local configs = findConfigs(dropPose)
    if #configs > 0 then
        print(string.format('Found %i different configs corresponding to the desired drop pose. Now selecting an appropriate valid config...', #configs))
        local dropConfig, passiveVizShape, validConfigs = selectOneValidConfig(configs, approachIkTr)
        sim.self:step() -- to make the passiveVizShape immediately visible

        -- try the valid configurations, closest first, until one is reachable
        local path
        for i = 1, #validConfigs do
            path = findPath(validConfigs[i])
            if path then
                dropConfig = validConfigs[i]
                break
            end
        end
        if path then
            print('Selected following drop config: ', (sim.Vector(dropConfig) * 180.0 / math.pi):data())
            print('Found a path from the current config to the drop config!')
            followPath(path)
            if passiveVizShape then
                passiveVizShape:remove()
            end
        else
            error('Failed finding a path from the current config to the drop config. Try increasing the search times.')
        end

        local pose = params.robotTip:getPose()
        pose = pose * approachIkTr
        moveToPose(pose) -- move towards drop location via IK

        setGripperData(true)
        sim.self:wait(0.5)

        moveToPose(dropPose) -- move back up again via IK

        if cube then
            cube:setParent(nil, {mode = 'keepAbsolutePose'})
        end
        sim.self:wait(0.5)
    else
        error('Failed finding a config corresponding to the desired drop pose.')
    end
end







