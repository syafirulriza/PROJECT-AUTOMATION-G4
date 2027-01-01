sim = require('sim')
function sysCall_init()
    corout = coroutine.create(coroutineMain)
end
function sysCall_actuation()
    if coroutine.status(corout) ~= 'dead' then
        local ok, errorMsg = coroutine.resume(corout)
        if errorMsg then
            error(debug.traceback(corout, errorMsg), 2)
        end
    end
end
function sysCall_cleanup()
end
function coroutineMain()
    local spawnPt = sim.getObject('/conveyorSystem/_ctrlPt[1]')
    local templateHandle = sim.getObject('/helmet_template')
    local colors = {
        {1, 1, 0}, -- Yellow
        {0, 0, 1}, -- Blue
        {1, 1, 1}  -- White
    }
    math.randomseed(sim.getSystemTime() * 1000)
    local spawnInterval = 2.25
    local movingTimer = spawnInterval
    while true do
        local beltStopped = (sim.getInt32Signal('objectDetected') == 1)
        if not beltStopped then
            movingTimer = movingTimer + sim.getSimulationTimeStep()
            if movingTimer >= spawnInterval then
                movingTimer = 0
                local chosenColor = colors[math.random(1, 3)]
                -- 1. Create the invisible physics carrier box (same stability as your original cube)
                local boxHandle = sim.createPrimitiveShape(sim.primitiveshape_cuboid, {0.055, 0.055, 0.045}, 0)
                sim.setObjectInt32Param(boxHandle, sim.shapeintparam_static, 0)
                sim.setObjectInt32Param(boxHandle, sim.shapeintparam_respondable, 1)
                sim.setShapeMass(boxHandle, 0.05)
                -- Make carrier box detectable and give it the sorting color (so robot script reads it)
                sim.setObjectSpecialProperty(
                    boxHandle,
                    sim.objectspecialproperty_detectable + sim.objectspecialproperty_measurable
                )
                sim.setShapeColor(boxHandle, nil, sim.colorcomponent_ambient_diffuse, chosenColor)
                -- Hide the carrier box visually (Visibility Layer 0 = hidden)
                sim.setObjectInt32Param(boxHandle, sim.objintparam_visibility_layer, 0)
                -- 2. Position carrier box slightly above conveyor start point
                local pos = sim.getObjectPosition(spawnPt, -1)
                pos[3] = pos[3] + 0.025
                sim.setObjectPosition(boxHandle, -1, pos)
                -- 3. Clone the STL helmet as a pure visual child attached to the carrier box
                local copies = sim.copyPasteObjects({templateHandle}, 0)
                local helmetVisual = copies[1]
                sim.setObjectInt32Param(helmetVisual, sim.shapeintparam_static, 1)
                sim.setObjectInt32Param(helmetVisual, sim.shapeintparam_respondable, 0)
                sim.setShapeColor(helmetVisual, nil, sim.colorcomponent_ambient_diffuse, chosenColor)
                -- Align helmet visual centered on the carrier box (adjust Z offset if needed)
                sim.setObjectPosition(helmetVisual, boxHandle, {0, 0, 0.025})
                sim.setObjectOrientation(helmetVisual, boxHandle, {0, 0, 0})
                sim.setObjectParent(helmetVisual, boxHandle, true)
            end
        end
        sim.switchThread()
    end
end
