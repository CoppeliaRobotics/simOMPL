local util = require 'simOMPL-2.util'

local M = {}

local function getSim()
    local ok, sim2 = pcall(require, 'sim-2')
    if not ok or not sim2 then
        error('the sim-2 API is required for marker-based visualization', 3)
    end
    return sim2
end

local function getProjection(space, projection)
    projection = projection or space:getDefaultProjection()
    if not projection then
        error('no default projection is registered for the state space', 3)
    end
    if projection:getDimension() ~= 3 then
        error('this function works only with 3D projections (set useForProjection on a pose/position component, or register a 3D projection)', 3)
    end
    return projection
end

local function colorObject(color)
    local sim2 = getSim()
    local Color = sim2.Color
    if type(color) == 'table' and type(color.isInstanceOf) == 'function' and color:isInstanceOf(Color) then
        return color
    end
    return Color(color or {0.5, 0.5, 0.5})
end

local function projectedState(projection, state)
    local p = projection:project(state)
    return {p[1] or 0, p[2] or 0, p[3] or 0}
end

local function drawOptions(opts, color, extraAttributes)
    if type(opts) == 'number' then
        return {lineSize = opts, color = color, extraAttributes = extraAttributes}
    end
    return opts or {}
end

-- Marker item sizes are expressed in scene units. Use the same value for all
-- three axes so that spheres/points/lines have a uniform size.
local function markerSize(size)
    return {size, size, size}
end

local function createMarker(sim2, itemType, size, color)
    local marker = sim2.scene:createObject({
        type = 'marker',
        ['marker.type'] = itemType,
        ['local'] = true,
        itemSize = markerSize(size),
        itemColor = color,
    })
    marker.selectable = false
    return marker
end

-- Add a list of 3D points to a marker. For points/spheres each point is one
-- item; for lines consecutive pairs of points form segments.
local function addPoints(sim2, marker, points)
    local n = #points
    if n == 0 then return end
    -- Build the 3 x n row-major matrix directly.  Turning a table of {x,y,z}
    -- rows into a sim matrix and transposing it is quadratic in the number of
    -- points, which matters for large planner-data roadmaps (thousands of
    -- line segments).
    local flat = {}
    for i = 1, n do flat[i] = points[i][1] end
    for i = 1, n do flat[n + i] = points[i][2] end
    for i = 1, n do flat[2 * n + i] = points[i][3] end
    marker:addItems(sim2.Matrix(3, n, flat))
end

-- @fun {lua_only=true} drawPath draw a PathGeometric with a marker made of 3D line segments
-- @arg table path an og.PathGeometric object
-- @arg {type='table',default={}} opts options: lineSize (marker item size in scene units), color, projection
-- @ret table markers table containing the created sim-2 marker object
function M.drawPath(path, opts, color, extraAttributes)
    opts = drawOptions(opts, color, extraAttributes)
    local space = path:getSpaceInformation():getStateSpace()
    local projection = getProjection(space, opts.projection)
    local sim2 = getSim()
    local lineSize = opts.lineSize or 0.01
    local marker = createMarker(sim2, 'lines', lineSize, colorObject(opts.color or 'red'))
    local segments = {}
    local previous
    for i = 0, path:getStateCount() - 1 do
        local current = projectedState(projection, path:getState(i))
        if previous then
            segments[#segments + 1] = previous
            segments[#segments + 1] = current
        end
        previous = current
    end
    addPoints(sim2, marker, segments)
    return {marker}
end

-- @fun {lua_only=true} drawPlannerData draw an ob.PlannerData graph with markers
-- @arg table data an ob.PlannerData object
-- @arg {type='table',default={}} opts options: pointSize, lineSize, color, startColor, goalColor, projection
-- @ret table markers table containing the created marker objects (vertices, edges, starts, goals)
function M.drawPlannerData(data, opts)
    opts = opts or {}
    local space = data:getSpaceInformation():getStateSpace()
    local projection = getProjection(space, opts.projection)
    local sim2 = getSim()
    local pointSize = opts.pointSize or 0.02
    local lineSize = opts.lineSize or 0.01
    local color = colorObject(opts.color or {0.5, 0.5, 0.5})
    local startColor = colorObject(opts.startColor or {0.5, 0.5, 0.5})
    local goalColor = colorObject(opts.goalColor or {0.5, 0.5, 0.5})

    local pointsMarker = createMarker(sim2, 'spheres', pointSize, color)
    local linesMarker = createMarker(sim2, 'lines', lineSize, color)
    local startMarker = createMarker(sim2, 'spheres', pointSize * 1.5, startColor)
    local goalMarker = createMarker(sim2, 'spheres', pointSize * 1.5, goalColor)

    local projected = {}
    local pointList = {}
    for i = 0, data:numVertices() - 1 do
        projected[i] = projectedState(projection, data:getVertex(i):getState())
        pointList[#pointList + 1] = projected[i]
    end
    addPoints(sim2, pointsMarker, pointList)

    local segments = {}
    for i = 0, data:numVertices() - 1 do
        for _, j in ipairs(data:getEdges(i)) do
            local a, b = projected[i], projected[j]
            if a and b then
                segments[#segments + 1] = a
                segments[#segments + 1] = b
            end
        end
    end
    addPoints(sim2, linesMarker, segments)

    local starts = {}
    for i = 0, data:numStartVertices() - 1 do
        local p = projected[data:getStartIndex(i)]
        if p then starts[#starts + 1] = p end
    end
    addPoints(sim2, startMarker, starts)

    local goals = {}
    for i = 0, data:numGoalVertices() - 1 do
        local p = projected[data:getGoalIndex(i)]
        if p then goals[#goals + 1] = p end
    end
    addPoints(sim2, goalMarker, goals)

    return {pointsMarker, linesMarker, startMarker, goalMarker}
end

-- @fun {lua_only=true} removeMarkers remove markers created by drawPath/drawPlannerData
-- @arg table markers a marker object or a table of marker objects/handles
function M.removeMarkers(markers)
    local sim2 = getSim()
    if sim2.Object:isobject(markers) then
        markers = {markers}
    end
    if type(markers) ~= 'table' then
        error('markers: expected a marker object or a table of markers', 2)
    end
    for _, marker in ipairs(markers) do
        local obj
        if sim2.Object:isobject(marker) then
            obj = marker
        elseif type(marker) == 'number' then
            obj = sim2.Object(marker)
        end
        if obj and obj:isValid() then
            obj:remove({noError = true})
        end
    end
end

-- @fun {lua_only=true} projectedPathLength compute path length in the default (or supplied) projection
-- @arg table path an og.PathGeometric object
-- @arg {type='table',default=nil} projection optional projection evaluator
-- @ret double length projected path length
function M.projectedPathLength(path, projection)
    local space = path:getSpaceInformation():getStateSpace()
    projection = projection or space:getDefaultProjection()
    if not projection then error('no default projection is registered for the state space', 2) end
    local length, previous = 0, nil
    for i = 0, path:getStateCount() - 1 do
        local p = projection:project(path:getState(i))
        if previous then
            local d = 0
            for j = 1, #p do d = d + (p[j] - previous[j]) ^ 2 end
            length = length + math.sqrt(d)
        end
        previous = p
    end
    return length
end

-- Historical name used by the old task-centric API.
M.getProjectedPathLength = M.projectedPathLength

-- @fun {lua_only=true} getReversedPath return a reversed copy of a path
-- @arg table path an og.PathGeometric object
-- @ret table reversed a new reversed path
function M.getReversedPath(path)
    local copy = path:copy()
    copy:reverse()
    return copy
end

function M.projectionSize(space)
    local projection = space:getDefaultProjection()
    if not projection then error('no default projection is registered for the state space', 2) end
    return projection:getDimension()
end

return M
