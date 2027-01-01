sim = require('sim')
function sysCall_init()
    sensorHandle = sim.getObject('..')
    conveyorHandle = sim.getObject('/conveyorSystem')
    beltSpeed = 0.10 -- Adjust if you want the belt faster or slower (in m/s)
end
function sysCall_actuation()
    local res, dist, detectedPoint, detectedObj = sim.readProximitySensor(sensorHandle)
    -- Only react to helmet carrier boxes, not to parts of the robot waiting above the belt
    if res > 0 and sim.getObjectAlias(detectedObj) == 'Cuboid' then
        -- Stop the conveyor belt using the exact buffer property from your conveyor model
        sim.setBufferProperty(conveyorHandle, 'customData.__ctrl__', sim.packTable({vel = 0.0}))
        -- Signal the robot that a box has arrived and pass its object handle
        sim.setInt32Signal('objectDetected', 1)
        sim.setInt32Signal('detectedBoxHandle', detectedObj)
    else
        -- Keep the conveyor belt moving forward
        sim.setBufferProperty(conveyorHandle, 'customData.__ctrl__', sim.packTable({vel = beltSpeed}))
        -- Clear the detection signal
        sim.setInt32Signal('objectDetected', 0)
    end
end
