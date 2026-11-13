# Plan: Kinova Robot Arm Adaptation for Impact Reaction Torque Validation

## 1. Objective & Motivation
Validate the new mathematical model predicting reaction torques transmitted through Harmonic Drive gearboxes during impact.
Because HRP-5P lacks joint torque sensors, experimental validation will be conducted on the 7-DOF **Kinova Gen3** manipulator (fixed base), equipped with joint strain-gauge torque sensors in every actuator.
The `HammeringTask_Torque` controller will be executed in torque control to perform the swing and impact, immediately transition to full compliance upon impact, and log the measured torque alongside modelled friction to isolate the impulse reaction torque.

The controller architecture developed on `main` will remain universal (auto-detecting fixed vs. floating base), with Kinova-specific workspace trajectories, limits, and configurations housed in the `kinova` branch and robot module configuration files.

---

## 2. System Architecture & Work Breakdown

```
+-----------------------------------------------------------------------------------+
| mc_kinova (Robot Module)                                                          |
|  - kinova_hammer.urdf / xacro: tool_frame -> Hammer -> Hammer_head (fixed joints) |
|  - Register "KinovaHammer" in module.cpp & CMakeLists.txt                        |
|  - Overridden joint torque limits (95 Nm J1-4, 45 Nm J5-7), gear ratio 100,      |
|    rotor inertias (0.40e-4 / 0.22e-4)                                             |
+-----------------------------------------+-----------------------------------------+
                                          |
                                          v
+-----------------------------------------------------------------------------------+
| HammeringTask_Torque (Controller - Branch: kinova)                                |
|  - Auto-detect fixed-base (robot().mb().joint(0).dof() == 0):                    |
|      * Bypass LIPM stabilizer task & anchor frame                                 |
|      * Bypass ground foot contact constraints                                     |
|      * Set supporting contact Jacobian J_c = 0                                    |
|  - Workspace & Trajectory:                                                        |
|      * Adapt nail target & B-spline downswing trajectory to Kinova reach (~0.85m)|
|  - etc/controllers/HammeringTask_Torque/kinova.yaml:                              |
|      * Impact limits: [95, 95, 95, 95, 45, 45, 45] Nm                             |
|      * Elastoplastic friction (Fs, Fc, D, vs, K, B) per joint                     |
+-----------------------------------------+-----------------------------------------+
                                          |
                                          v
+-----------------------------------------------------------------------------------+
| Post-Impact Compliance & Reaction Torque Logging                                 |
|  - Full compliance post-impact (zero task stiffness, pure gravity compensation)   |
|  - Logging.cpp:                                                                   |
|      * Measured torque from joint sensors: realRobot().jointTorques()             |
|      * Modelled friction torque: tau_fric_model                                   |
|      * Friction-compensated reaction torque: tau_measured +/- tau_fric_model      |
|      * Comparison with offline impact model prediction                            |
+-----------------------------------------------------------------------------------+
```

---

## 3. Detailed Implementation Steps

### Step 1: Kinova Robot Description with Hammer (`mc_kinova`)
1. **Define `kinova_hammer.urdf`**:
   - In [xacro/gen3_hammer.xacro](file:///home/ronan/Projects/src/mc_kinova/xacro/gen3_hammer.xacro) or [urdf/kinova_hammer.urdf](file:///home/ronan/Projects/src/mc_kinova/urdf/kinova_hammer.urdf):
     - Instantiate standard Gen3 (7-DOF, fixed base, vision=false).
     - Add fixed joint `hammer_root` linking `tool_frame` to `Hammer`.
     - Add fixed joint `hammer_head` linking `Hammer` to `Hammer_head`.
     - Use identical inertial and physical parameters as HRP-5P shockless hammer ($m \approx 0.99$ kg).
2. **Register `KinovaHammer` in `mc_kinova`**:
   - In [src/module.cpp](file:///home/ronan/Projects/src/mc_kinova/src/module.cpp):
     - Add factory handler for `"KinovaHammer"`:
       ```cpp
       if(n == "KinovaHammer")
       {
         auto kinova_hammer = mc_robots::KinovaRobotModule("kinova_hammer", false, true);
         return new mc_rbdyn::RobotModule(std::move(kinova_hammer));
       }
       ```
   - In [CMakeLists.txt](file:///home/ronan/Projects/src/mc_kinova/CMakeLists.txt):
     - Add generation and install target for `kinova_hammer.urdf`.
   - Verify with `tests/test_kinova_loader.cpp`.

---

### Step 2: Controller Generalization for Fixed-Base Manipulators (`HammeringTask_Torque`)
1. **Dynamic Base Detection in `reset()`**:
   - In [src/HammeringTask_Torque.cpp](file:///home/ronan/Projects/src/HammeringTask_Torque/src/HammeringTask_Torque.cpp):
     - Check `bool is_fixed_base = (robot().mb().joint(0).dof() == 0);`.
     - When `is_fixed_base == true`:
       - Skip `mc_tasks::lipm_stabilizer::StabilizerTask` instantiation and solver addition.
       - Skip `addContact({robot().name(), "ground", "LeftFoot", "AllGround"})` and `RightFoot`.
       - Bypass anchor frame velocity computation.
     - When `is_fixed_base == false`:
       - Retain standard biped LIPM stabilizer and foot contacts.
2. **Contact Jacobian $J_c$ Handling in `HammeringSwing.cpp`**:
   - In [src/states/HammeringSwing.cpp](file:///home/ronan/Projects/src/HammeringTask_Torque/src/states/HammeringSwing.cpp):
     - For fixed-base robots (`is_fixed_base`), set $J_c = \text{MatrixXd}(0, N)$ and contact force $F_c = 0$.
     - Equations of motion reduce directly to:
       $$M(q)\ddot{q} + h(q) = \tau + J_{\text{hammer}}^T F_{\text{impact}}$$
3. **Posture Task & Dimension Offsets in `Logging.cpp`**:
   - Verify `floatingBaseDofs = robot().mb().joint(0).dof();` (which evaluates to 0 for Kinova, 6 for HRP-5P).
   - Ensure all DOF-indexed and joint-indexed vectors in `Logging.cpp` map correctly across both configurations without index out-of-bounds.

---

### Step 3: Kinova Configuration & Per-Joint Friction (`kinova.yaml`)
1. **Create Controller Configuration**:
   - Create `etc/controllers/HammeringTask_Torque/kinova.yaml` (installed to `${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/HammeringTask_Torque/kinova.yaml`):
     - **Impact Torque Limits**:
       - `joint_1` .. `joint_4`: $95.0$ N·m
       - `joint_5` .. `joint_7`: $45.0$ N·m
     - **Elastoplastic Friction Parameters**:
       - Values extracted from identified `mc_kortex` parameters:
         - `joint_1`–`joint_4`: $F_S = 3.0$ N·m, $F_C = 2.8$ N·m, $D = 2.416$ N·m·s/rad, $v_S = 0.035$ rad/s, $K = 3000$ N·m/rad, $B = 30$ N·m·s/rad
         - `joint_5`–`joint_7`: $F_S = 1.25$ N·m, $F_C = 1.25$ N·m, $D = 1.100$ N·m·s/rad, $v_S = 0.035$ rad/s, $K = 2000$ N·m/rad, $B = 20$ N·m·s/rad
2. **Workspace & Trajectory Tuning**:
   - Nail position: table height in front of Kinova base (e.g., $x \approx 0.50$ m, $y \approx 0.0$ m, $z \approx 0.25$ m).
   - B-spline waypoint and swing arc configured within Kinova joint limits (joints 2, 4, 6 limits).

---

### Step 4: Post-Impact Full Compliance & Torque Sensing
1. **Post-Impact Compliance in `HammeringRetract` / Post-Impact State**:
   - Upon impact detection ($F_{\text{impact}} > F_{\text{th}}$):
     - Immediately set `posture->stiffness(0.0)` and `transform_task_->stiffness(0.0)`.
     - Robot enters pure zero-stiffness compliance (commanded torque equals gravity compensation only, or minimal damping to prevent drift).
2. **Sensor Torque & Friction-Compensated Reaction Torque Logging**:
   - In [src/Logging.cpp](file:///home/ronan/Projects/src/HammeringTask_Torque/src/Logging.cpp):
     - Add `realRobot().jointTorques()` entries:
       - `Sensors_JointTorque_{joint_name}`: raw measured strain-gauge torque from `realRobot().jointTorques()[jIndex]`.
     - Add modelled friction entry:
       - `Friction_Model_{joint_name}`: $\tau_{\text{fric\_model}}(q, \dot{q})$ computed by the elastoplastic friction model.
     - Add friction-compensated reaction torque entry:
       - Net measured reaction torque: $\Delta \tau_{\text{measured}} = \tau_{\text{measured}} - g(q)$
       - Impact reaction torque: $\tau_{\text{impact\_isolated}} = \Delta \tau_{\text{measured}} - \text{sign}(\dot{q}) |\tau_{\text{fric\_model}}|$
       - In magnitude during impact deceleration ($\dot{q} > 0$):
         $$|\tau_{\text{impact}}| = |\Delta \tau_{\text{measured}}| + |\tau_{\text{fric\_model}}|$$
         (Because joint friction and external impact both oppose forward motion, friction absorbs part of the shock; the net torque reaching the Harmonic Drive sensor is $|\tau_{\text{sensor}}| = |\tau_{\text{impact}}| - |\tau_{\text{fric}}|$, so the true external impact torque is $|\tau_{\text{sensor}}| + |\tau_{\text{fric}}|$).

---

### Step 5: Verification & Simulation Pipeline
1. **Unit / Loader Test**:
   - Build `mc_kinova` and verify `KinovaHammer` loads via `mc_rbdyn::RobotLoader`.
2. **Controller Unit Test**:
   - Add Kinova test case in `HammeringTask_Torque/test/test_kinova_hammering.cpp` loading `KinovaHammer` and verifying QP solves without constraint violation.
3. **Simulation in `mc_mujoco`**:
   - Configure `kinova_hammer` simulation in `mc_mujoco` with nail obstacle.
   - Run hammering trajectory, verify impact transition, compliance trigger, and log generation.
4. **Hardware Validation Preparation**:
   - Connect via `mc_kortex` to physical Kinova Gen3, verify torque sensor feedback in datastore/realRobot, and compare post-impact logs with the offline impact model.
