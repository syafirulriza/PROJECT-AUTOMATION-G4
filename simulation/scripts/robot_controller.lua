sim = require('sim')
function sysCall_init()
    corout = coroutine.create(coroutineMain)
    dropJobs = {} -- helmets still falling; they move while the arm drives back
end
function sysCall_actuation()
    if coroutine.status(corout) ~= 'dead' then
        local ok, errorMsg = coroutine.resume(corout)
        if errorMsg then
            error(debug.traceback(corout, errorMsg), 2)
        end
    end
    -- Move every falling helmet by one step, so the arm does not have to wait for it
    for i = #dropJobs, 1, -1 do
        local ok, errorMsg = coroutine.resume(dropJobs[i])
        if not ok then
            error(debug.traceback(dropJobs[i], errorMsg), 2)
        end
        if coroutine.status(dropJobs[i]) == 'dead' then
            table.remove(dropJobs, i)
        end
    end
end
function sysCall_cleanup()
end
function moveManipSphere(targetPose, maxVel, accel, jerk)
    accel = accel or 3 -- m/s^2
    jerk = jerk or 20 -- m/s^3
    local currentPose = sim.getObjectPose(manipSphere, -1)
    sim.moveToPose(
        -1,
        currentPose,
        {maxVel, maxVel, maxVel, maxVel * 2},
        {accel, accel, accel, accel * 5 / 3},
        {jerk, jerk, jerk, jerk * 2},
        targetPose,
        function(pose)
            sim.setObjectPose(manipSphere, -1, pose)
        end
    )
end
-- Smoothly drops the helmet from the release point above the pail down into its resting slot
function dropHelmetSmoothly(boxHandle, targetPail, localTargetPos)
    sim.setObjectParent(boxHandle, -1, true)
    local startPose = sim.getObjectPose(boxHandle, -1)
    -- Convert target slot inside the pail into world coordinates
    local worldTargetPos = sim.multiplyVector(sim.getObjectMatrix(targetPail, -1), localTargetPos)
    local pailQuat = sim.getObjectQuaternion(targetPail, -1)
    local endPose = {
        worldTargetPos[1], worldTargetPos[2], worldTargetPos[3],
        pailQuat[1], pailQuat[2], pailQuat[3], pailQuat[4]
    }
    -- Smooth downward fall (up to 1.0 m/s) so the helmet visibly drops into the pail instead of teleporting
    sim.moveToPose(
        -1,
        startPose,
        {1.0, 1.0, 1.0, 1.0},
        {3.0, 3.0, 3.0, 4.0},
        {20.0, 20.0, 20.0, 30.0},
        endPose,
        function(pose)
            sim.setObjectPose(boxHandle, -1, pose)
        end
    )
    -- Lock static & non-respondable once seated at the bottom so it never shakes
    sim.setObjectInt32Param(boxHandle, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(boxHandle, sim.shapeintparam_respondable, 0)
    sim.setObjectParent(boxHandle, targetPail, true)
    sim.setObjectPosition(boxHandle, targetPail, localTargetPos)
    sim.setObjectOrientation(boxHandle, targetPail, {0, 0, 0})
end
function identifyBoxColor(boxHandle)
    local res, rgb = sim.getShapeColor(boxHandle, nil, sim.colorcomponent_ambient_diffuse)
    local r, g, b = rgb[1], rgb[2], rgb[3]
    if r > 0.7 and g > 0.7 and b < 0.3 then
        return 'yellow'
    elseif b > 0.7 and r < 0.3 then
        return 'blue'
    else
        return 'white'
    end
end
function coroutineMain()
    manipSphere = sim.getObject('/redundantRobot/redundantRob_manipSphere')
    vacuumCup = sim.getObject('/redundantRobot/redundantRob_link6/BaxterVacuumCup')
    homeDummy = sim.getObject('/home_pos')
    pickDummy = sim.getObject('/pick_pos')
    yellowDrop = sim.getObject('/yellow_drop')
    blueDrop = sim.getObject('/blue_drop')
    whiteDrop = sim.getObject('/white_drop')
    local pails = {
        yellow = sim.getObject('/yellow_pail'),
        blue   = sim.getObject('/blue_pail'),
        white  = sim.getObject('/white_pail')
    }
    local dropDummies = {
        yellow = yellowDrop,
        blue   = blueDrop,
        white  = whiteDrop
    }
    local pailCounts = { yellow = 0, blue = 0, white = 0 }
    local homePose = sim.getObjectPose(homeDummy, -1)
    moveManipSphere(homePose, 0.60, 1.2, 0.5) -- gentle first move
    while true do
        local detected = sim.getInt32Signal('objectDetected')
        if detected == 1 then
            local boxHandle = sim.getInt32Signal('detectedBoxHandle')
            local colorName = 'white'
            if boxHandle and boxHandle > 0 and sim.isHandle(boxHandle) then
                colorName = identifyBoxColor(boxHandle)
            end
            local dropDummy = dropDummies[colorName]
            local targetPail = pails[colorName]
            local pickPose = sim.getObjectPose(pickDummy, -1)
            local approachPose = {
                pickPose[1], pickPose[2], pickPose[3] + 0.10,
                pickPose[4], pickPose[5], pickPose[6], pickPose[7]
            }
            -- 1. Approach and lower onto helmet at pick_pos
            moveManipSphere(approachPose, 0.9)
            moveManipSphere(pickPose, 0.6)
            -- 2. Grasp helmet carrier box
            if boxHandle and boxHandle > 0 and sim.isHandle(boxHandle) then
                sim.setObjectInt32Param(boxHandle, sim.shapeintparam_static, 1)
                sim.setObjectParent(boxHandle, vacuumCup, true)
            end
            sim.wait(0.15)
            -- 3. Lift clear of conveyor
            moveManipSphere(approachPose, 0.9)
            -- 4. Move ABOVE the pail rim (robot arm stays completely outside the pail)
            local dropPose = sim.getObjectPose(dropDummy, -1)
            moveManipSphere(dropPose, 0.9)
            -- 5. Release and visibly drop helmet down into its neat slot inside the pail
            if boxHandle and boxHandle > 0 and sim.isHandle(boxHandle) then
                local idx = pailCounts[colorName]
                pailCounts[colorName] = idx + 1
                local col = idx % 2
                local row = math.floor(idx / 2) % 2
                local layer = math.floor(idx / 4)
                local offsetX = (col == 0) and -0.032 or 0.032
                local offsetY = (row == 0) and -0.032 or 0.032
                local offsetZ = -0.055 + (layer * 0.045)
                local slot = {offsetX, offsetY, offsetZ}
                table.insert(dropJobs, coroutine.create(function()
                    dropHelmetSmoothly(boxHandle, targetPail, slot)
                end))
                sim.wait(0.10) -- vacuum release time
            end
            -- 6. Go straight back above pick_pos and wait for the next helmet
            moveManipSphere(approachPose, 0.9)
        end
        sim.switchThread()
    end
end
