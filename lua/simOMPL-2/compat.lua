-- Compatibility helpers applied to the ompl-lua userdata types.
--
-- simOMPL-2 is a thin CoppeliaSim-oriented shim on top of ompl-lua.  A few
-- historical simOMPL-2 conveniences differ from the ompl-lua API (planner
-- solve returns solved/status, boolean simplification results, planner
-- validation, PathSimplifier defaults, ...).  They are installed here on the
-- ompl-lua usertype method tables so that existing scripts keep working.

local ompl = require 'ompl'
local ob, og = ompl.base, ompl.geometric
local util = require 'simOMPL-2.util'

local M = {}

local REQUIRES_SAMPLEABLE_GOAL = {
    ABITstar = true, AITstar = true, AORRTC = true, AOXRRTConnect = true,
    ATRRT = true, BFMT = true, BiEST = true, BiRLRT = true, BITstar = true,
    BiTRRT = true, BKPIECE1 = true, BLITstar = true, EIRMstar = true,
    EITstar = true, EST = true, FMT = true, LazyLBTRRT = true, LazyPRM = true,
    LazyPRMstar = true, LBKPIECE1 = true, PRM = true, PRMstar = true,
    ProjEST = true, RRTConnect = true, SBL = true, SPARS = true,
    SPARStwo = true, STRRTstar = true, TRRTstar = true,
}

local function emptyTable(t)
    for i = #t, 1, -1 do t[i] = nil end
end

local function install(omplModule)
    if omplModule.__simompl2CompatInstalled then return end
    omplModule.__simompl2CompatInstalled = true

    local probeSpace = ob.RealVectorStateSpace(1)
    local probeState = probeSpace:allocState()
    local probeSI = ob.SpaceInformation(probeSpace)
    local probeGoal = ob.Goal(probeSI, function() return false, 0 end)
    local probePD = ob.ProblemDefinition(probeSI)
    local probePlanner = og.RRT(probeSI)
    local probeSetup = og.SimpleSetup(probeSI)
    local probeData = ob.PlannerData(probeSI)
    local probeSimplifier = og.PathSimplifier(probeSI)
    local probePath = og.PathGeometric(probeSI)
    local probeValidity = ob.StateValidityChecker(probeSI, function() return true end)
    local probeMotion = ob.MotionValidator(probeSI, function() return true end)
    local probeProjection = ob.ProjectionEvaluator(probeSpace, 1, function() return {0} end)
    local probeSampler = ob.ValidStateSampler(probeSI,
        function() return {0} end, function() return {0} end)

    local spaceIdx = util.methods(probeSpace)
    local siIdx = util.methods(probeSI)
    local goalIdx = util.methods(probeGoal)
    local pdIdx = util.methods(probePD)
    local plannerIdx = util.methods(probePlanner)
    local setupIdx = util.methods(probeSetup)
    local dataIdx = util.methods(probeData)
    local simplifierIdx = util.methods(probeSimplifier)
    local pathIdx = util.methods(probePath)
    local validityIdx = util.methods(probeValidity)
    local motionIdx = util.methods(probeMotion)
    local projectionIdx = util.methods(probeProjection)
    local samplerIdx = util.methods(probeSampler)

    -- ------------------------------------------------------------------
    -- ob.State: callable factory plus State:isstate
    -- ------------------------------------------------------------------
    local rawStateFactory = ob.State
    local stateMT = debug.getmetatable(probeState)
    local StateFactory = {}
    function StateFactory:isstate(value)
        return type(value) == 'userdata' and debug.getmetatable(value) == stateMT
    end
    setmetatable(StateFactory, {
        __call = function(_, ...) return rawStateFactory(...) end,
    })
    ob.State = StateFactory

    -- ------------------------------------------------------------------
    -- StateSpace
    -- ------------------------------------------------------------------
    local rawAddSubspace = spaceIdx.addSubspace
    if rawAddSubspace then
        spaceIdx.addSubspace = function(self, subspace, weight)
            if weight == nil then weight = util.getSpaceWeight(subspace) end
            rawAddSubspace(self, subspace, weight)
            if util.onSpaceChanged then util.onSpaceChanged(self) end
            return self
        end
    end
    spaceIdx.getKind = function(self) return util.getSpaceKind(self) end
    spaceIdx.getComponentWeight = function(self) return util.getSpaceWeight(self) end
    spaceIdx.isInstanceOf = function(self, cls)
        if type(cls) == 'table' and cls.__simStateSpaceKind ~= nil then
            return util.getSpaceKind(self) == cls.__simStateSpaceKind
        end
        return false
    end

    -- ------------------------------------------------------------------
    -- Goal
    -- ------------------------------------------------------------------
    local rawGoalGetState = goalIdx.getState
    goalIdx.getState = function(self, index)
        if index ~= nil then return self:getStateAt(index) end
        return rawGoalGetState(self)
    end

    -- ------------------------------------------------------------------
    -- ProblemDefinition: start-state tracking and helpers
    -- ------------------------------------------------------------------
    local pdStarts = {}
    local function startsFor(pd)
        for i = #pdStarts, 1, -1 do
            if pdStarts[i].pd == pd then return pdStarts[i].starts end
        end
        local starts = {}
        pdStarts[#pdStarts + 1] = {pd = pd, starts = starts}
        return starts
    end

    local rawAddStartState = pdIdx.addStartState
    local rawClearStartStates = pdIdx.clearStartStates
    local rawSetStartAndGoalStates = pdIdx.setStartAndGoalStates
    local rawSetGoal = pdIdx.setGoal

    pdIdx.addStartState = function(self, state)
        local space = self:getSpaceInformation():getStateSpace()
        local copy = util.toState(space, state):copy()
        rawAddStartState(self, state)
        local starts = startsFor(self)
        starts[#starts + 1] = copy
        return self
    end

    pdIdx.clearStartStates = function(self)
        rawClearStartStates(self)
        emptyTable(startsFor(self))
        return self
    end

    pdIdx.setStartAndGoalStates = function(self, startState, goalState, threshold)
        local space = self:getSpaceInformation():getStateSpace()
        local copy = util.toState(space, startState):copy()
        if threshold ~= nil then
            rawSetStartAndGoalStates(self, startState, goalState, threshold)
        else
            rawSetStartAndGoalStates(self, startState, goalState)
        end
        local starts = startsFor(self)
        emptyTable(starts)
        starts[1] = copy
        if util.onProblemGoalSet then util.onProblemGoalSet(self, self:getGoal()) end
        return self
    end

    pdIdx.hasStartState = function(self, state)
        local space = self:getSpaceInformation():getStateSpace()
        local candidate = util.toState(space, state)
        local starts = startsFor(self)
        for i = 1, #starts do
            if space:equalStates(starts[i], candidate) then return true, i - 1 end
        end
        return false
    end

    pdIdx.getStartState = function(self, index)
        local starts = startsFor(self)
        local state = starts[index + 1]
        if not state then error('start state index out of range', 2) end
        return state:copy()
    end

    pdIdx.setGoalState = function(self, goalState, threshold)
        local si = self:getSpaceInformation()
        local goal = ob.GoalState(si)
        goal:setState(goalState)
        if threshold ~= nil then goal:setThreshold(threshold) end
        self:setGoal(goal)
        return self
    end

    pdIdx.setGoal = function(self, goal)
        rawSetGoal(self, goal)
        if util.onProblemGoalSet then util.onProblemGoalSet(self, goal) end
        return self
    end

    pdIdx.hasOptimizationObjective = function(self)
        local ok, objective = pcall(self.getOptimizationObjective, self)
        return ok and objective ~= nil
    end

    -- ------------------------------------------------------------------
    -- Planner: validation, objective setup, historical solve result
    -- ------------------------------------------------------------------
    local plannerLastStatus = {}
    local function setLastStatus(planner, status)
        for i = #plannerLastStatus, 1, -1 do
            if plannerLastStatus[i].planner == planner then
                plannerLastStatus[i].status = status
                return
            end
        end
        plannerLastStatus[#plannerLastStatus + 1] = {planner = planner, status = status}
    end
    local function getLastStatus(planner)
        for i = #plannerLastStatus, 1, -1 do
            if plannerLastStatus[i].planner == planner then return plannerLastStatus[i].status end
        end
        return nil
    end

    local function validateGoal(pdef, level)
        local goal = pdef:getGoal()
        if not goal then error('problem definition has no goal', level) end
        local goalType = goal:getType()
        if goalType == ob.GoalType.state then
            local ok, state = pcall(goal.getState, goal)
            if not ok or not state then error('GoalState has no state set', level) end
        elseif goalType == ob.GoalType.states then
            local ok, hasStates = pcall(goal.hasStates, goal)
            if not ok or not hasStates then error('GoalStates has no states', level) end
        end
        return goal
    end

    local function validatePlannerProblem(planner)
        local pdef = planner:getProblemDefinition()
        if not pdef then error('planner has no problem definition', 3) end
        local goal = validateGoal(pdef, 3)
        local name = planner:getName()
        if REQUIRES_SAMPLEABLE_GOAL[name] and not goal:hasType(ob.GoalType.sampleableRegion) then
            error('planner ' .. name ..
                ' requires a sampleable goal (GoalState, GoalStates or GoalSampleableRegion)', 3)
        end
        return pdef
    end

    local function ensureOptimizingObjective(planner, pdef)
        if not pdef then return end
        local ok, objective = pcall(pdef.getOptimizationObjective, pdef)
        if ok and objective == nil then
            local specs = planner:getSpecs()
            if specs and specs.optimizingPaths then
                pdef:setOptimizationObjective(ob.PathLengthOptimizationObjective(planner:getSpaceInformation()))
            end
        end
    end

    -- OMPL invokes Lua callbacks from C++.  While the simulation is running,
    -- sim-2 property access can trigger automatic thread switching; switching
    -- from inside a Lua callback invoked by C++ raises "attempt to yield
    -- across a C-call boundary".  Put the current script in stepping mode for
    -- the duration of the C++ call: automatic yielding/preemption is then
    -- suppressed, and the script steps only when it asks to.  The stepping
    -- level is cumulative, so only toggle it when it was not already enabled.
    -- Plain Lua tests run without a sim-2 script object and call fn directly.
    local function withYieldsSuppressed(fn, ...)
        local sim2 = util.getSim2()
        local script = sim2 and sim2.self
        if not (script and type(script.setStepping) == 'function' and
                type(script.getStepping) == 'function') then
            return fn(...)
        end
        if script:getStepping() then
            return fn(...)
        end
        script:setStepping(true)
        local results = table.pack(pcall(fn, ...))
        script:setStepping(false)
        if not results[1] then error(results[2], 0) end
        return table.unpack(results, 2, results.n)
    end

    -- Optional helper for user-level blocks that move the scene themselves
    -- (outside the automatically wrapped simOMPL-2 API).  Normal scripts do
    -- not need it: every callback-invoking OMPL method and every simOMPL-2
    -- helper wraps itself.  Nested calls are safe.
    M.withStepping = withYieldsSuppressed

    -- Find the simulation-bound state space associated with a wrapped call.
    -- Most OMPL objects expose getSpaceInformation(); projection evaluators
    -- expose getSpace(), and PathSimplifier methods receive the path whose
    -- getSpaceInformation() identifies the space.
    local stateSpaceModule
    local function getStateSpaceModule()
        if stateSpaceModule == nil then
            local ok, mod = pcall(require, 'simOMPL-2.sim.StateSpace')
            stateSpaceModule = ok and mod or false
        end
        return stateSpaceModule or nil
    end

    local function spaceOf(value)
        if type(value) ~= 'userdata' then return nil end
        for _, name in ipairs({ 'getSpaceInformation', 'getStateSpace', 'getSpace' }) do
            local accessor = value[name]
            if type(accessor) == 'function' then
                local ok, result = pcall(accessor, value)
                if ok and result then
                    if name == 'getSpaceInformation' then
                        local ok2, space = pcall(result.getStateSpace, result)
                        if ok2 and space then return space end
                    else
                        return result
                    end
                end
            end
        end
        return nil
    end

    local function boundSpaceFor(self, ...)
        local StateSpace = getStateSpaceModule()
        if not StateSpace then return nil end
        local candidates = table.pack(self, ...)
        for i = 1, candidates.n do
            local space = spaceOf(candidates[i])
            if space and StateSpace.hasBinding(space) then return space end
        end
        return nil
    end

    -- Call a callback-invoking method in stepping mode and leave the bound
    -- scene exactly as it was before the call.  OMPL callbacks commonly apply
    -- each sampled state to the scene and leave it at the last checked state;
    -- restoring the snapshot while stepping is still enabled means an
    -- automatic thread switch after the call can never display an intermediate
    -- pose, even between two consecutive simOMPL-2 calls.  Nested guarded calls
    -- simply run: the outermost call owns the snapshot and restoration.
    local guardDepth = 0
    local function withGuardedCall(self, fn, ...)
        if guardDepth > 0 then
            return fn(self, ...)
        end
        local sim2 = util.getSim2()
        local script = sim2 and sim2.self
        local hasStepping = script and type(script.setStepping) == 'function' and
            type(script.getStepping) == 'function'
        local wasStepping = false
        if hasStepping then
            wasStepping = script:getStepping()
            if not wasStepping then script:setStepping(true) end
        end
        guardDepth = guardDepth + 1
        local StateSpace = getStateSpaceModule()
        local guard
        if StateSpace then
            local space = boundSpaceFor(self, ...)
            if space then
                local ok, created = pcall(StateSpace.newStateGuard, space)
                if ok then guard = created end
            end
        end
        local results = table.pack(pcall(fn, self, ...))
        local restoreOk, restoreErr = true, nil
        if guard then restoreOk, restoreErr = pcall(guard.restore, guard) end
        guardDepth = guardDepth - 1
        if hasStepping and not wasStepping then script:setStepping(false) end
        if not results[1] then error(results[2], 0) end
        if not restoreOk then error(restoreErr, 0) end
        return table.unpack(results, 2, results.n)
    end

    local function wrapMethod(index, name)
        local raw = index[name]
        if type(raw) ~= 'function' then return end
        index[name] = function(self, ...)
            return withGuardedCall(self, raw, ...)
        end
    end

    local rawPlannerSolve = plannerIdx.solve
    local rawPlannerSetProblemDefinition = plannerIdx.setProblemDefinition

    plannerIdx.setProblemDefinition = function(self, pdef)
        local result = rawPlannerSetProblemDefinition(self, pdef)
        ensureOptimizingObjective(self, pdef)
        return result or self
    end

    plannerIdx.solve = function(self, maxTime)
        validatePlannerProblem(self)
        local status
        if maxTime == nil then
            status = withGuardedCall(self, rawPlannerSolve, 1.0)
        else
            status = withGuardedCall(self, rawPlannerSolve, maxTime)
        end
        setLastStatus(self, status)
        return status:isSolved(), status
    end

    plannerIdx.getLastStatus = function(self)
        return getLastStatus(self) or ob.PlannerStatus(0)
    end

    -- ------------------------------------------------------------------
    -- SimpleSetup
    -- ------------------------------------------------------------------
    local setupAllocators = {}
    local function setupAllocatorFor(setup)
        for i = #setupAllocators, 1, -1 do
            if setupAllocators[i].setup == setup then return setupAllocators[i].allocator end
        end
        return nil
    end

    local rawSetupSolve = setupIdx.solve
    local rawSetupSetup = setupIdx.setup
    local rawSetupSimplify = setupIdx.simplifySolution
    local rawSetupSetGoal = setupIdx.setGoal
    local rawSetupSetStartAndGoalStates = setupIdx.setStartAndGoalStates
    local rawSetupSetGoalState = setupIdx.setGoalState

    local function refreshSetupProjection(self)
        if util.onProblemGoalSet then
            local pdef = self:getProblemDefinition()
            if pdef then util.onProblemGoalSet(pdef, pdef:getGoal()) end
        end
    end

    setupIdx.setStartAndGoalStates = function(self, ...)
        local result = rawSetupSetStartAndGoalStates(self, ...)
        refreshSetupProjection(self)
        return result or self
    end

    setupIdx.setGoalState = function(self, ...)
        local result = rawSetupSetGoalState(self, ...)
        refreshSetupProjection(self)
        return result or self
    end

    setupIdx.setPlannerAllocator = function(self, allocator)
        assert(type(allocator) == 'function', 'planner allocator must be a function')
        for i = #setupAllocators, 1, -1 do
            if setupAllocators[i].setup == self then
                setupAllocators[i].allocator = allocator
                local planner = allocator(self:getSpaceInformation())
                if planner then self:setPlanner(planner) end
                return self
            end
        end
        setupAllocators[#setupAllocators + 1] = {setup = self, allocator = allocator}
        local planner = allocator(self:getSpaceInformation())
        if planner then self:setPlanner(planner) end
        return self
    end

    setupIdx.getPlannerAllocator = function(self)
        return setupAllocatorFor(self)
    end

    setupIdx.solve = function(self, maxTime)
        local pdef = self:getProblemDefinition()
        if not pdef then error('SimpleSetup has no problem definition', 2) end
        -- Validate before setup: when no planner is set, OMPL's default-planner
        -- selection dereferences the goal and would crash on a missing goal.
        validateGoal(pdef, 2)
        withYieldsSuppressed(rawSetupSetup, self)
        local planner = self:getPlanner()
        if planner then
            validatePlannerProblem(planner)
            ensureOptimizingObjective(planner, pdef)
        end
        local status
        if maxTime == nil then
            status = withGuardedCall(self, rawSetupSolve, 1.0)
        else
            status = withGuardedCall(self, rawSetupSolve, maxTime)
        end
        return status:isSolved(), status
    end

    setupIdx.simplifySolution = function(self, duration)
        if duration == nil or (type(duration) == 'number' and duration <= 0) then
            withGuardedCall(self, rawSetupSimplify)
        else
            withGuardedCall(self, rawSetupSimplify, duration)
        end
        return self:haveSolutionPath()
    end

    -- setup itself does not invoke Lua callbacks (and may run while a
    -- compound state space is still being assembled), so only keep stepping
    -- protection here; no scene snapshot is needed.
    setupIdx.setup = function(self)
        return withYieldsSuppressed(rawSetupSetup, self)
    end

    setupIdx.setGoal = function(self, goal)
        local result = rawSetupSetGoal(self, goal)
        if util.onProblemGoalSet then util.onProblemGoalSet(self:getProblemDefinition(), goal) end
        return result or self
    end

    -- ------------------------------------------------------------------
    -- PlannerData: historical numeric edge weights
    -- ------------------------------------------------------------------
    local rawGetEdgeWeight = dataIdx.getEdgeWeight
    dataIdx.getEdgeWeight = function(self, a, b)
        local ok, weight = pcall(rawGetEdgeWeight, self, a, b)
        if not ok then return nil end
        if type(weight) == 'userdata' and weight.value then return weight:value() end
        return weight
    end

    -- ------------------------------------------------------------------
    -- PathGeometric: the historical API returned independent state copies.
    -- ompl-lua returns non-owning views into the path, which dangle as soon
    -- as the path is modified (for example by setStates()).
    -- ------------------------------------------------------------------
    local rawPathGetState = pathIdx.getState
    local rawPathGetStates = pathIdx.getStates
    pathIdx.getState = function(self, index)
        return rawPathGetState(self, index):copy()
    end
    pathIdx.getStates = function(self)
        local states = rawPathGetStates(self)
        local copies = {}
        for i = 1, #states do copies[i] = states[i]:copy() end
        return copies
    end

    -- ------------------------------------------------------------------
    -- PathSimplifier: defaults and historical aliases
    -- ------------------------------------------------------------------
    local rawSimplify = simplifierIdx.simplify
    local rawReduceVertices = simplifierIdx.reduceVertices
    local rawCollapseCloseVertices = simplifierIdx.collapseCloseVertices
    local rawSmoothBSpline = simplifierIdx.smoothBSpline
    local rawRopeShortcutPath = simplifierIdx.ropeShortcutPath
    local rawPartialShortcutPath = simplifierIdx.partialShortcutPath
    local rawFindBetterGoal = simplifierIdx.findBetterGoal
    local rawSimplifyMax = simplifierIdx.simplifyMax

    simplifierIdx.simplify = function(self, path, maxTime, atLeastOnce)
        if maxTime == nil then maxTime = 1.0 end
        if atLeastOnce == nil then atLeastOnce = true end
        return withGuardedCall(self, rawSimplify, path, maxTime, atLeastOnce)
    end

    simplifierIdx.simplifyMax = function(self, path)
        return withGuardedCall(self, rawSimplifyMax, path)
    end

    simplifierIdx.reduceVertices = function(self, path, maxSteps, maxEmptySteps, rangeRatio)
        return withGuardedCall(self, rawReduceVertices, path, maxSteps or 0, maxEmptySteps or 0,
            rangeRatio or 0.33)
    end

    simplifierIdx.collapseCloseVertices = function(self, path, maxSteps, maxEmptySteps)
        return withGuardedCall(self, rawCollapseCloseVertices, path, maxSteps or 0,
            maxEmptySteps or 0)
    end

    simplifierIdx.smoothBSpline = function(self, path, maxSteps, minChange)
        return withGuardedCall(self, rawSmoothBSpline, path, maxSteps or 5,
            minChange or 2.220446049250313e-16)
    end

    simplifierIdx.ropeShortcutPath = function(self, path, delta, equivalenceTolerance)
        return withGuardedCall(self, rawRopeShortcutPath, path, delta or 1.0,
            equivalenceTolerance or 0.1)
    end

    simplifierIdx.partialShortcutPath = function(self, path, maxSteps, maxEmptySteps, rangeRatio, snapToVertex)
        return withGuardedCall(self, rawPartialShortcutPath, path, maxSteps or 0,
            maxEmptySteps or 0, rangeRatio or 0.33, snapToVertex or 0.005)
    end

    simplifierIdx.findBetterGoal = function(self, path, maxTime, samplingAttempts, rangeRatio, snapToVertex)
        return withGuardedCall(self, rawFindBetterGoal, path, maxTime or 1.0,
            samplingAttempts or 10, rangeRatio or 0.33, snapToVertex or 0.005)
    end

    simplifierIdx.setFreeStates = function(self, flag)
        self:freeStates(flag and true or false)
        return self
    end

    simplifierIdx.simplifyPath = function(self, path, maxTime)
        if maxTime == nil then return self:simplifyMax(path) end
        if type(maxTime) == 'number' and maxTime < 0 then return self:simplifyMax(path) end
        return self:simplify(path, maxTime)
    end

    local rawPathSimplifier = og.PathSimplifier
    og.PathSimplifier = function(si, goal, objective)
        if goal == nil then return rawPathSimplifier(si) end
        if objective == nil then return rawPathSimplifier(si, goal) end
        return rawPathSimplifier(si, goal, objective)
    end

    -- ------------------------------------------------------------------
    -- Other C++ entry points that may invoke Lua callbacks (state validity,
    -- motion validation, goals, projections, samplers, path checks).  Guard
    -- them too, so scripts that call these directly while the simulation is
    -- running are also safe from yield-across-C-boundary errors.
    -- ------------------------------------------------------------------
    wrapMethod(siIdx, 'isValid')
    wrapMethod(siIdx, 'checkMotion')
    wrapMethod(goalIdx, 'isSatisfied')
    wrapMethod(goalIdx, 'distanceGoal')
    wrapMethod(projectionIdx, 'project')
    wrapMethod(validityIdx, 'isValid')
    wrapMethod(validityIdx, 'clearance')
    wrapMethod(motionIdx, 'checkMotion')
    wrapMethod(samplerIdx, 'sample')
    wrapMethod(samplerIdx, 'sampleNear')
    wrapMethod(pathIdx, 'check')
    wrapMethod(pathIdx, 'checkAndRepair')
    wrapMethod(pathIdx, 'clearance')

    -- ------------------------------------------------------------------
    -- StateSpaceKind / compatibility tables
    -- ------------------------------------------------------------------
    ob.StateSpaceKind = util.StateSpaceKind
    omplModule.StateSpaceKind = util.StateSpaceKind

    M.indexes = {
        space = spaceIdx,
        goal = goalIdx,
        problemDefinition = pdIdx,
        planner = plannerIdx,
        simpleSetup = setupIdx,
        plannerData = dataIdx,
        pathSimplifier = simplifierIdx,
        path = pathIdx,
        motionValidator = motionIdx,
    }
end

M.install = install
M.validatePlannerProblem = function(planner)
    local pdef = planner:getProblemDefinition()
    if not pdef then error('planner has no problem definition', 2) end
    local goal = pdef:getGoal()
    if not goal then error('problem definition has no goal', 2) end
    local goalType = goal:getType()
    if goalType == ob.GoalType.state then
        local ok, state = pcall(goal.getState, goal)
        if not ok or not state then error('GoalState has no state set', 2) end
    elseif goalType == ob.GoalType.states then
        local ok, hasStates = pcall(goal.hasStates, goal)
        if not ok or not hasStates then error('GoalStates has no states', 2) end
    end
    local name = planner:getName()
    if REQUIRES_SAMPLEABLE_GOAL[name] and not goal:hasType(ob.GoalType.sampleableRegion) then
        error('planner ' .. name ..
            ' requires a sampleable goal (GoalState, GoalStates or GoalSampleableRegion)', 2)
    end
    return pdef
end

return M
