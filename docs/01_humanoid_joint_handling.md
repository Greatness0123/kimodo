# Humanoid Joint Handling and Configuration

This document provides a highly detailed guide on how humanoid skeletons are handled inside the Kimodo project, detailing their hierarchical structure, mathematical transformations, and coordinate frame conversions. It also provides concrete, physics-ready configurations (including joint types, angular limits, and solver parameters) to enable smooth physical simulations of these skeletons in modern rigid-body engines like Rapier.

---

## 1. Primary Skeleton: SOMASkeleton77

The **SOMASkeleton77** is Kimodo's primary, high-detail humanoid model. It features a dense 77-joint hierarchy, providing complete structural chains for complex motions, down to the intricate movements of individual fingers and toes.

### 1.1 Complete Bone Hierarchy & Joint Index Mapping

The index mapping and parent-child linkages defined in `kimodo/skeleton/definitions.py` are mapped as follows:

| Index | Joint Name | Parent Joint Name | Semantic Group |
|:---:|:---|:---|:---|
| 0 | `Hips` | *Root (None)* | Pelvis / Root |
| 1 | `Spine1` | `Hips` | Spine / Torso |
| 2 | `Spine2` | `Spine1` | Spine / Torso |
| 3 | `Chest` | `Spine2` | Spine / Torso |
| 4 | `Neck1` | `Chest` | Neck & Head |
| 5 | `Neck2` | `Neck1` | Neck & Head |
| 6 | `Head` | `Neck2` | Neck & Head |
| 7 | `HeadEnd` | `Head` | Neck & Head (End Effector) |
| 8 | `Jaw` | `Head` | Face / Facial |
| 9 | `LeftEye` | `Head` | Face / Facial |
| 10 | `RightEye` | `Head` | Face / Facial |
| 11 | `LeftShoulder` | `Chest` | Left Arm & Shoulder |
| 12 | `LeftArm` | `LeftShoulder` | Left Arm & Shoulder |
| 13 | `LeftForeArm` | `LeftArm` | Left Arm & Shoulder |
| 14 | `LeftHand` | `LeftForeArm` | Left Arm & Shoulder |
| 15 | `LeftHandThumb1` | `LeftHand` | Left Hand (Thumb Chain) |
| 16 | `LeftHandThumb2` | `LeftHandThumb1` | Left Hand (Thumb Chain) |
| 17 | `LeftHandThumb3` | `LeftHandThumb2` | Left Hand (Thumb Chain) |
| 18 | `LeftHandThumbEnd` | `LeftHandThumb3` | Left Hand (Thumb Chain) |
| 19 | `LeftHandIndex1` | `LeftHand` | Left Hand (Index Chain) |
| 20 | `LeftHandIndex2` | `LeftHandIndex1` | Left Hand (Index Chain) |
| 21 | `LeftHandIndex3` | `LeftHandIndex2` | Left Hand (Index Chain) |
| 22 | `LeftHandIndex4` | `LeftHandIndex3` | Left Hand (Index Chain) |
| 23 | `LeftHandIndexEnd` | `LeftHandIndex4` | Left Hand (Index Chain) |
| 24 | `LeftHandMiddle1` | `LeftHand` | Left Hand (Middle Chain) |
| 25 | `LeftHandMiddle2` | `LeftHandMiddle1` | Left Hand (Middle Chain) |
| 26 | `LeftHandMiddle3` | `LeftHandMiddle2` | Left Hand (Middle Chain) |
| 27 | `LeftHandMiddle4` | `LeftHandMiddle3` | Left Hand (Middle Chain) |
| 28 | `LeftHandMiddleEnd` | `LeftHandMiddle4` | Left Hand (Middle Chain) |
| 29 | `LeftHandRing1` | `LeftHand` | Left Hand (Ring Chain) |
| 30 | `LeftHandRing2` | `LeftHandRing1` | Left Hand (Ring Chain) |
| 31 | `LeftHandRing3` | `LeftHandRing2` | Left Hand (Ring Chain) |
| 32 | `LeftHandRing4` | `LeftHandRing3` | Left Hand (Ring Chain) |
| 33 | `LeftHandRingEnd` | `LeftHandRing4` | Left Hand (Ring Chain) |
| 34 | `LeftHandPinky1` | `LeftHand` | Left Hand (Pinky Chain) |
| 35 | `LeftHandPinky2` | `LeftHandPinky1` | Left Hand (Pinky Chain) |
| 36 | `LeftHandPinky3` | `LeftHandPinky2` | Left Hand (Pinky Chain) |
| 37 | `LeftHandPinky4` | `LeftHandPinky3` | Left Hand (Pinky Chain) |
| 38 | `LeftHandPinkyEnd` | `LeftHandPinky4` | Left Hand (Pinky Chain) |
| 39 | `RightShoulder` | `Chest` | Right Arm & Shoulder |
| 40 | `RightArm` | `RightShoulder` | Right Arm & Shoulder |
| 41 | `RightForeArm` | `RightArm` | Right Arm & Shoulder |
| 42 | `RightHand` | `RightForeArm` | Right Arm & Shoulder |
| 43 | `RightHandThumb1` | `RightHand` | Right Hand (Thumb Chain) |
| 44 | `RightHandThumb2` | `RightHandThumb1` | Right Hand (Thumb Chain) |
| 45 | `RightHandThumb3` | `RightHandThumb2` | Right Hand (Thumb Chain) |
| 46 | `RightHandThumbEnd` | `RightHandThumb3` | Right Hand (Thumb Chain) |
| 47 | `RightHandIndex1` | `RightHand` | Right Hand (Index Chain) |
| 48 | `RightHandIndex2` | `RightHandIndex1` | Right Hand (Index Chain) |
| 49 | `RightHandIndex3` | `RightHandIndex2` | Right Hand (Index Chain) |
| 50 | `RightHandIndex4` | `RightHandIndex3` | Right Hand (Index Chain) |
| 51 | `RightHandIndexEnd` | `RightHandIndex4` | Right Hand (Index Chain) |
| 52 | `RightHandMiddle1` | `RightHand` | Right Hand (Middle Chain) |
| 53 | `RightHandMiddle2` | `RightHandMiddle1` | Right Hand (Middle Chain) |
| 54 | `RightHandMiddle3` | `RightHandMiddle2` | Right Hand (Middle Chain) |
| 55 | `RightHandMiddle4` | `RightHandMiddle3` | Right Hand (Middle Chain) |
| 56 | `RightHandMiddleEnd` | `RightHandMiddle4` | Right Hand (Middle Chain) |
| 57 | `RightHandRing1` | `RightHand` | Right Hand (Ring Chain) |
| 58 | `RightHandRing2` | `RightHandRing1` | Right Hand (Ring Chain) |
| 59 | `RightHandRing3` | `RightHandRing2` | Right Hand (Ring Chain) |
| 60 | `RightHandRing4` | `RightHandRing3` | Right Hand (Ring Chain) |
| 61 | `RightHandRingEnd` | `RightHandRing4` | Right Hand (Ring Chain) |
| 62 | `RightHandPinky1` | `RightHand` | Right Hand (Pinky Chain) |
| 63 | `RightHandPinky2` | `RightHandPinky1` | Right Hand (Pinky Chain) |
| 64 | `RightHandPinky3` | `RightHandPinky2` | Right Hand (Pinky Chain) |
| 65 | `RightHandPinky4` | `RightHandPinky3` | Right Hand (Pinky Chain) |
| 66 | `RightHandPinkyEnd` | `RightHandPinky4` | Right Hand (Pinky Chain) |
| 67 | `LeftLeg` | `Hips` | Left Leg & Foot |
| 68 | `LeftShin` | `LeftLeg` | Left Leg & Foot |
| 69 | `LeftFoot` | `LeftShin` | Left Leg & Foot |
| 70 | `LeftToeBase` | `LeftFoot` | Left Leg & Foot |
| 71 | `LeftToeEnd` | `LeftToeBase` | Left Leg & Foot (End Effector) |
| 72 | `RightLeg` | `Hips` | Right Leg & Foot |
| 73 | `RightShin` | `RightLeg` | Right Leg & Foot |
| 74 | `RightFoot` | `RightShin` | Right Leg & Foot |
| 75 | `RightToeBase` | `RightFoot` | Right Leg & Foot |
| 76 | `RightToeEnd` | `RightToeBase` | Right Leg & Foot (End Effector) |

### 1.2 Semantic Joint Groups

These lists correspond directly to structural subdivisions defined dynamically inside `SkeletonBase` for end-effector handling:
- **Left Foot Chain**: `["LeftFoot", "LeftToeBase", "LeftToeEnd"]`
- **Right Foot Chain**: `["RightFoot", "RightToeBase", "RightToeEnd"]`
- **Left Hand Chain**: `["LeftHand", "LeftHandThumb1"..."LeftHandPinkyEnd"]` (26 joints total)
- **Right Hand Chain**: `["RightHand", "RightHandThumb1"..."RightHandPinkyEnd"]` (26 joints total)
- **Hips (Root Orientation Base Pair)**: `["RightLeg", "LeftLeg"]`

---

## 2. Reduced Skeletons & Mapping Layouts

Kimodo supports multiple other configurations. Here is how they represent and map their simplified configurations to `SOMASkeleton77`.

### 2.1 SOMASkeleton30 (Reduced Body)

`SOMASkeleton30` is a compact 30-joint representation designed for efficient ML modeling and quick inference, cutting away fine finger and toe segments:
- **Foot Chains**: Reduced to `["LeftFoot", "LeftToeBase"]` and `["RightFoot", "RightToeBase"]`. No `ToeEnd` joints.
- **Hand Chains**: Simplified to just `["LeftHand", "LeftHandThumbEnd", "LeftHandMiddleEnd"]` and `["RightHand", "RightHandThumbEnd", "RightHandMiddleEnd"]`.
- **Conversion Math (`SOMA30` ↔ `SOMA77`)**:
  - **Expansion (`SOMA30` ➔ `SOMA77`)**: The system utilizes a static rest pose file (`relaxed_hands_rest_pose.npy`) that defines high-fidelity relaxed hand rotations `[77, 3, 3]`. At runtime, a 3D matrix batch of size `[B, T, 30, 3, 3]` is combined with this template. The 30 active local joint rotations are sliced and stamped into their corresponding slots of the `SOMA77` template, while the remaining 47 micro-joints default to the relaxed resting positions.
  - **Slicing (`SOMA77` ➔ `SOMA30`)**: Implemented via a joint-index array mask (`skel_slice`) that selects only the matching 30 joint indices from the 77-joint array, discarding the high-detail chains.

### 2.2 G1Skeleton34 (Unitree G1 Robot)

The `G1Skeleton34` corresponds to the 32 articulated links plus 2 toe endpoints of the Unitree G1 humanoid robot:
- **Root**: `pelvis_skel`
- **Lower Body (Left/Right)**: `hip_pitch_skel` ➔ `hip_roll_skel` ➔ `hip_yaw_skel` ➔ `knee_skel` ➔ `ankle_pitch_skel` ➔ `ankle_roll_skel` ➔ `toe_base`.
- **Spine**: `waist_yaw_skel` ➔ `waist_roll_skel` ➔ `waist_pitch_skel`.
- **Upper Body (Left/Right)**: `shoulder_pitch_skel` ➔ `shoulder_roll_skel` ➔ `shoulder_yaw_skel` ➔ `elbow_skel` ➔ `wrist_roll_skel` ➔ `wrist_pitch_skel` ➔ `wrist_yaw_skel` ➔ `hand_roll_skel`.

### 2.3 SMPLXSkeleton22 (SMPL-X Body-Only)

A standard 22-joint SMPL-X format without finger/toe configurations, containing standard root (`pelvis`), legs (`hip`, `knee`, `ankle`, `foot`), torso (`spine1`, `spine2`, `spine3`, `neck`, `head`), and arms (`collar`, `shoulder`, `elbow`, `wrist`).

---

## 3. Mathematical Translation & Kinematics

In both kinematic tracking and physics-to-mesh rendering, converting between local relative joints and global coordinates is essential.

### 3.1 Forward Kinematics (FK) Formulation

The forward kinematics function computes global rotations $\mathbf{R}_j^g \in \text{SO}(3)$ and global positions $\mathbf{p}_j^g \in \mathbb{R}^3$ for each joint $j$ given their local relative rotations $\mathbf{R}_j^l$ and root translations $\mathbf{p}_{\text{root}}$:

1. **Relative Joint Offset Calculation**:
   The rest-pose coordinate offset vector of joint $j$ relative to its parent joint $p = \text{parent}(j)$ is given by:
   $$\mathbf{t}_j^{\text{rel}} = \mathbf{p}_j^{\text{neutral}} - \mathbf{p}_p^{\text{neutral}}$$
   For the root joint, $\mathbf{t}_{\text{root}}^{\text{rel}} = \mathbf{0}$ (since pelvis offset is subtracted for global tracking).

2. **Level-wise Kinematic Tree Traversal**:
   Joint indices are grouped into hierarchical tree-depth layers `idx_levs = [L0, L1, L2, ...]`. The transformation updates are propagated sequentially:
   - **For Root ($j = \text{root}$)**:
     $$\mathbf{R}_{\text{root}}^g = \mathbf{R}_{\text{root}}^l$$
     $$\mathbf{T}_{\text{root}} = \begin{bmatrix} \mathbf{R}_{\text{root}}^g & \mathbf{t}_{\text{root}}^{\text{rel}} \\ \mathbf{0}^T & 1 \end{bmatrix}$$
   - **For Child Joint $j$ (where parent $p$ is already updated)**:
     $$\mathbf{R}_j^g = \mathbf{R}_p^g \mathbf{R}_j^l$$
     $$\mathbf{T}_j = \mathbf{T}_p \begin{bmatrix} \mathbf{R}_j^l & \mathbf{t}_j^{\text{rel}} \\ \mathbf{0}^T & 1 \end{bmatrix}$$
     Expanding the matrix product reveals:
     $$\mathbf{p}_j^g = \mathbf{p}_p^g + \mathbf{R}_p^g \mathbf{t}_j^{\text{rel}}$$
     In homogeneous coordinates, the composite $4 \times 4$ transformation matrix $\mathbf{T}_j$ is computed as:
     $$\mathbf{T}_j = \begin{bmatrix} \mathbf{R}_j^g & \mathbf{p}_j^g \\ \mathbf{0}^T & 1 \end{bmatrix}$$

3. **Global Translation Offsetting**:
   Once the tree of positions relative to the root is solved ($\mathbf{p}_j^{\text{no\_root}}$), the actual global positions in world coordinates are computed by adding the root translation:
   $$\mathbf{p}_j^g = \mathbf{p}_j^{\text{no\_root}} + \mathbf{p}_{\text{root}}$$

### 3.2 6D Continuous Rotation Representation

Neural networks model rotations more stably in continuous spaces. Kimodo represents local and global joint rotations using the 6D formulation.

- **Mapping 6D to 3D Rotation Matrix ($\text{SO}(3)$)**:
  Given a 6D vector $\mathbf{v} = [\mathbf{a}_1, \mathbf{a}_2]$ where $\mathbf{a}_1, \mathbf{a}_2 \in \mathbb{R}^3$, we construct three orthonormal column vectors $\mathbf{b}_1, \mathbf{b}_2, \mathbf{b}_3$ defining the rotation matrix $\mathbf{R}$:
  $$\mathbf{b}_1 = \text{normalize}(\mathbf{a}_1) = \frac{\mathbf{a}_1}{\|\mathbf{a}_1\|}$$
  $$\mathbf{b}_2 = \text{normalize}\left(\mathbf{a}_2 - (\mathbf{b}_1 \cdot \mathbf{a}_2)\mathbf{b}_1\right)$$
  $$\mathbf{b}_3 = \mathbf{b}_1 \times \mathbf{b}_2$$
  $$\mathbf{R} = \begin{bmatrix} \mathbf{b}_1 & \mathbf{b}_2 & \mathbf{b}_3 \end{bmatrix}$$
- **Mapping Matrix back to 6D**:
  Simply extract the first two columns of the rotation matrix:
  $$\mathbf{v}_{6D} = \begin{bmatrix} \mathbf{R}_{:, 0} \\ \mathbf{R}_{:, 1} \end{bmatrix}$$

### 3.3 Global-to-Local Rotation Conversion

When resolving physics state changes, global rotation states must be decomposed back to parent-relative local rotations:
$$\mathbf{R}_j^l = \left(\mathbf{R}_p^g\right)^{-1} \mathbf{R}_j^g = \left(\mathbf{R}_p^g\right)^T \mathbf{R}_j^g$$
For the root joint, $\mathbf{R}_{\text{root}}^l = \mathbf{R}_{\text{root}}^g$.

---

## 4. Physics Joint Configuration and Simulator Tuning

To bring `SOMASkeleton77` to life inside a physical simulator like Rapier, we map the skeleton to a dynamic ragdoll (articulated rigid body multibody tree).

### 4.1 Joint Type Mapping

| Joint Group | Physical Joint Type | Degrees of Freedom | Primary Movement Plane |
|:---|:---:|:---:|:---|
| **Hips (Root)** | Free (6-DoF Joint) | 6 (3 Trans, 3 Rot) | Full 3D Translation/Rotation |
| **Spine1, Spine2, Chest** | Spherical (Ball Joint) | 3 DoF | Flexion/Extension, Lateral, Twist |
| **Neck1, Neck2, Head** | Spherical (Ball Joint) | 3 DoF | Pitch, Roll, Yaw |
| **Shoulder (L/R)** | Spherical (Ball Joint) | 3 DoF | Abduction/Adduction, Swing, Twist |
| **Elbow (L/R)** | Revolute (Hinge Joint) | 1 DoF | Flexion/Extension (around local X/Y) |
| **Wrist (L/R)** | Spherical (Ball Joint) | 3 DoF | Pitch, Yaw, Roll |
| **Leg / Hip Joint (L/R)**| Spherical (Ball Joint) | 3 DoF | Flexion/Extension, Lateral, Rotation |
| **Shin / Knee (L/R)** | Revolute (Hinge Joint) | 1 DoF | Flexion/Extension (around local X) |
| **Ankle / Foot (L/R)** | Spherical (Ball Joint) | 3 DoF | Dorsiflexion, Inversion, Rotation |
| **ToeBase (L/R)** | Revolute (Hinge Joint) | 1 DoF | Toe bend/flexion |
| **Fingers (Knuckle - MCP)**| Spherical (Ball Joint) | 3 DoF | Flexion/Extension, Spread, Minor Twist |
| **Fingers (PIP, DIP, IP)**| Revolute (Hinge Joint) | 1 DoF | Flexion/Extension |

### 4.2 Recommended Angular Limits (Radians)

Setting realistic angular limits prevents the body from bending into unnatural shapes and stabilizes solver limits.

*   **Spine (Spine1 ➔ Chest)**:
    *   Flexion/Extension: $[-0.3, 0.6]$ rad
    *   Lateral Bending: $[-0.4, 0.4]$ rad
    *   Twisting: $[-0.5, 0.5]$ rad
*   **Neck (Neck1, Neck2)**:
    *   Pitch: $[-0.4, 0.5]$ rad
    *   Roll: $[-0.3, 0.3]$ rad
    *   Yaw: $[-0.6, 0.6]$ rad
*   **Shoulder**:
    *   Swing (Forward/Back): $[-1.0, 1.8]$ rad
    *   Abduction/Adduction: $[-1.4, 0.4]$ rad
    *   Twist: $[-1.2, 1.2]$ rad
*   **Elbow**:
    *   Flexion/Extension: $[0.0, 2.4]$ rad (0 is fully extended)
*   **Wrist**:
    *   Flexion/Extension: $[-0.8, 0.8]$ rad
    *   Adduction/Abduction: $[-0.4, 0.4]$ rad
*   **Hip (Leg)**:
    *   Flexion/Extension: $[-0.5, 1.8]$ rad
    *   Abduction/Adduction: $[-0.6, 0.4]$ rad
    *   Twist: $[-0.6, 0.6]$ rad
*   **Knee (Shin)**:
    *   Flexion: $[0.0, 2.5]$ rad (fully bent to straight)
*   **Ankle**:
    *   Flexion/Extension: $[-0.6, 0.4]$ rad
    *   Inversion/Eversion: $[-0.3, 0.3]$ rad
*   **Finger Knuckles (MCP - Thumb1, Index1, Middle1, Ring1, Pinky1)**:
    *   Flexion/Extension: $[-0.2, 1.4]$ rad
    *   Abduction/Adduction (Spread): $[-0.2, 0.2]$ rad
*   **Finger Mid/Distal (PIP, DIP, IP - Thumb2, Index2..4, etc.)**:
    *   Flexion/Extension: $[0.0, 1.6]$ rad

### 4.3 Simulator Mass, Stiffness, and Damping Parameters

| Limb Segment Group | Mass (kg) | Stiffness ($k_p$) | Damping ($k_d$) | Max Joint Torque (Nm) |
|:---|:---:|:---:|:---:|:---:|
| **Torso / Chest / Pelvis** | 25.0 - 30.0 | 400.0 | 40.0 | 300.0 |
| **Upper Leg (Thigh)** | 8.0 - 10.0 | 350.0 | 35.0 | 250.0 |
| **Lower Leg (Shin)** | 4.0 - 5.0 | 300.0 | 30.0 | 180.0 |
| **Foot** | 1.2 - 1.5 | 250.0 | 25.0 | 100.0 |
| **Upper Arm (Arm)** | 2.5 - 3.5 | 200.0 | 20.0 | 120.0 |
| **Forearm** | 1.5 - 2.0 | 150.0 | 15.0 | 80.0 |
| **Hand** | 0.5 - 0.6 | 100.0 | 10.0 | 40.0 |
| **Head / Neck** | 4.5 - 5.0 | 200.0 | 20.0 | 100.0 |
| **Finger Joint (Each)** | 0.015 - 0.03 | 5.0 | 0.25 | 1.5 |

---

## 5. Crucial Strategy for Finger Micro-Joints

Simulating 77 joints, of which **50 belong to the hands/fingers** (25 per hand), introduces extreme numerical challenges. If simulated using standard parameter configurations, finger micro-joints suffer from **Solver Explosion**—a state of numerical instability causing high-frequency jittering, joint stretching, or complete physics engine crashes.

### 5.1 Root Causes of Solver Explosion in High-DoF Hands
1. **Mass-Ratio Instability**: In traditional rigid-body engines, connecting a very heavy body (like a $2.0\,\text{kg}$ forearm or $0.5\,\text{kg}$ hand) to a very light body (like a $0.015\,\text{kg}$ finger segment) creates a severe mass ratio (greater than $30:1$). The solver's constraint matrices become ill-conditioned, leading to numerical divergence.
2. **Short Bone Lengths**: Extremely small coordinate offsets (finger bones are only $1.5 - 3.0\,\text{cm}$ long) cause small rounding errors to trigger huge rotational velocities, generating massive correction forces.
3. **Deep Kinematic Chains**: Each finger consists of 5 joints in sequence (`Thumb1 ➔ ThumbEnd`, `Index1 ➔ IndexEnd`). Errors accumulate rapidly along these deep chains.

### 5.2 Tactical Strategies for Stable Hand Physics in Rapier

To prevent solver explosion, the following architectural and mathematical constraints must be configured inside Rapier:

#### A. Mass & Inertia Inflation (Mass-Clamping)
- **Rule**: Clamp the maximum mass ratio of parent to child bodies to **no more than 5:1**.
- **Implementation**: Artificially inflate the mass of individual finger bones from their actual physiological weight ($15\,\text{g}$) to a minimum floor of **$0.08\,\text{kg} - 0.1\,\text{kg}$**.
- **Inertia Scaling**: Manually override and inflate the diagonal entries of the local Inertia Tensor matrix of the finger segments. Scale them by a factor of $5.0 - 10.0$. This increases rotational inertia, resisting high-frequency angular acceleration and dampening micro-jitter.

#### B. Substepping and Solver Iterations
- **Solver Settings**: Increase Rapier's constraint solver parameter settings. Set `velocityIterations` to at least **24** and `positionIterations` to **12**.
- **Temporal Substepping**: Do not run the physics engine at a standard $60\,\text{Hz}$ rate ($dt = 16.67\,\text{ms}$) for high-DoF hands. Instead, execute the physics step at $120\,\text{Hz} - 240\,\text{Hz}$ ($dt = 4.16\,\text{ms}$) and interpolate the render transform matrix over frames.

#### C. Micro-Joint Constraint Regularization
- **Critical Damping Formulation**: Always drive finger joint actuators using critically damped spring settings:
  $$d_{\text{critical}} = 2 \sqrt{m \cdot k_p}$$
  Using the inflated finger mass $m = 0.1\,\text{kg}$ and a soft stiffness of $k_p = 5.0$:
  $$d_{\text{finger}} \approx 2 \sqrt{0.1 \times 5.0} \approx 1.41\,\text{Ns/m}$$
  This soft, heavily-damped setup acts as a high-frequency low-pass mechanical filter.
- **Velocity Clamping**: Limit the maximum angular velocity of finger joints to $15.0\,\text{rad/s}$ to prevent runaway rotational energy.

#### D. Hybrid Kinematic-Dynamic Kinematic Simplification (Welding)
- **Strategic Welding**: For dynamic gameplay or scenarios where fingers do not require individual physical force response (e.g. they only need to grasp standard items or follow aesthetic paths), **kinematically weld** distal segments:
  - Keep knuckles (`Index1`, `Middle1`, etc.) as dynamic spherical or revolute joints.
  - Weld distal joints (`Index2`, `Index3`, `Index4`, `IndexEnd`) directly to their proximal parent as a single rigid collider body.
  - Apply the generated kinematic bone rotations inside the vertex shader as standard skinning transforms, bypassing the rigid-body solver for distal fingers while maintaining a visually responsive hand.
