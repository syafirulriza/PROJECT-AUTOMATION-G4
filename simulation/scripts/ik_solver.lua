sim = require('sim')
simIK = require('simIK')
function sysCall_init()
    local simBase = sim.getObject('..')
    local simTip = sim.getObject(':/redundantRob_tip')
    local simTarget = sim.getObject(':/redundantRob_target')
    -- Create an IK environment
    ikEnv = simIK.createEnvironment()
    -- Create undamped IK group (fast, exact convergence)
    ikGroup_undamped = simIK.createGroup(ikEnv)
    simIK.setGroupCalculation(ikEnv, ikGroup_undamped, simIK.method_pseudo_inverse, 0, 6)
    simIK.addElementFromScene(ikEnv, ikGroup_undamped, simBase, simTip, simTarget, simIK.constraint_pose)
    -- Create damped IK group (fallback for singularities or out-of-reach targets)
    ikGroup_damped = simIK.createGroup(ikEnv)
    simIK.setGroupCalculation(ikEnv, ikGroup_damped, simIK.method_damped_least_squares, 1, 99)
    simIK.addElementFromScene(ikEnv, ikGroup_damped, simBase, simTip, simTarget, simIK.constraint_pose)
end
function sysCall_actuation()
    -- Try solving with the undamped method first
    if simIK.handleGroup(ikEnv, ikGroup_undamped, {syncWorlds = true}) ~= simIK.result_success then
        -- Fall back to the damped solver if target is near a singularity or out of reach
        simIK.handleGroup(ikEnv, ikGroup_damped, {syncWorlds = true})
        sim.addLog(sim.verbosity_scriptwarnings, "IK solver used damped fallback.")
    end
end
function sysCall_cleanup()
    if ikEnv then
        simIK.eraseEnvironment(ikEnv)
    end
end
