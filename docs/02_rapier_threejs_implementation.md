# Recreating Humanoid Physics with Rapier and Three.js

This document provides a comprehensive, step-by-step architectural design and concrete implementation guide for recreating the Kimodo motion project using **TypeScript**, **Three.js**, and the WASM-based **@dimforge/rapier3d** physics engine.

---

## 1. Architectural Overview

Recreating a physically-simulated humanoid character requires synchronizing three distinct systems:
1.  **Kinematic Motion Generator (Kimodo)**: Computes continuous skeletal poses (local joint rotations $\mathbf{R}_j^l$ and root positions $\mathbf{p}_{\text{root}}$) at a constant rate (e.g., $30\,\text{Hz}$ or $60\,\text{Hz}$).
2.  **Physics Simulation Engine (Rapier)**: Runs a rigid-body dynamic world using an articulated multibody tree (featherstone formulation) or a joint-constraint system at $120\,\text{Hz} - 240\,\text{Hz}$. Joints are driven by virtual PD (Proportional-Derivative) motors trying to match the kinematic target poses.
3.  **3D Rendering Engine (Three.js)**: Reads the physical state from Rapier, transforms world coordinates back into parent-relative bone coordinates, updates the `SkinnedMesh` armature, and renders the character at the browser's refresh rate ($60\,\text{Hz} - 144\,\text{Hz}$).

```
[ Kimodo Motion NPZ ] ➔ [ Interpolator / Target Generator ]
                                   │
                                   ▼ (Desire Poses θ_des)
                       [ PD Joint Motor Controllers ]
                                   │
                                   ▼ (Torques / Forces)
                       [ Rapier3D WASM Simulator ]
                                   │
                                   ▼ (Global Rigidbody Transforms M_global)
                       [ Coordinate Space Sync Bridge ]
                                   │
                                   ▼ (Local Bone Transforms M_local)
                       [ Three.js WebGL Skinned Mesh ]
```

---

## 2. Step-by-Step TypeScript Implementation Guide

### Step 1: Initializing Three.js and Rapier3D WASM

First, configure the rendering engine and load the WebAssembly binary of Rapier asynchronously.

```typescript
import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';

export class PhysicsSimulationApp {
    private scene!: THREE.Scene;
    private camera!: THREE.PerspectiveCamera;
    private renderer!: THREE.WebGLRenderer;
    private clock!: THREE.Clock;

    public physicsWorld!: RAPIER.World;
    public isInitialized = false;

    constructor() {
        this.initGraphics();
        this.initPhysics().then(() => {
            this.isInitialized = true;
            this.animate();
        });
    }

    private initGraphics() {
        this.scene = new THREE.Scene();
        this.scene.background = new THREE.Color(0x111115);
        this.scene.fog = new THREE.FogExp2(0x111115, 0.05);

        this.camera = new THREE.PerspectiveCamera(60, window.innerWidth / window.innerHeight, 0.1, 100);
        this.camera.position.set(0, 2, 5);

        this.renderer = new THREE.WebGLRenderer({ antialias: true });
        this.renderer.setSize(window.innerWidth, window.innerHeight);
        this.renderer.shadowMap.enabled = true;
        this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
        document.body.appendChild(this.renderer.domElement);

        this.clock = new THREE.Clock();

        // Standard lighting
        const ambientLight = new THREE.AmbientLight(0xffffff, 0.4);
        this.scene.add(ambientLight);

        const dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
        dirLight.position.set(5, 10, 5);
        dirLight.castShadow = true;
        dirLight.shadow.mapSize.width = 2048;
        dirLight.shadow.mapSize.height = 2048;
        this.scene.add(dirLight);

        // Ground plane
        const floorGeo = new THREE.PlaneGeometry(50, 50);
        const floorMat = new THREE.MeshStandardMaterial({ color: 0x222225, roughness: 0.8 });
        const floor = new THREE.Mesh(floorGeo, floorMat);
        floor.rotation.x = -Math.PI / 2;
        floor.receiveShadow = true;
        this.scene.add(floor);
    }

    private async initPhysics() {
        // Load WASM modules
        await RAPIER.init();

        // Define gravity vector (y points up)
        const gravity = { x: 0.0, y: -9.81, z: 0.0 };
        this.physicsWorld = new RAPIER.World(gravity);

        // Add physical ground plane
        const groundBodyDesc = RAPIER.RigidBodyDesc.fixed();
        const groundBody = this.physicsWorld.createRigidBody(groundBodyDesc);
        const groundColliderDesc = RAPIER.ColliderDesc.halfspace({ x: 0, y: 1, z: 0 });
        this.physicsWorld.createCollider(groundColliderDesc, groundBody);
    }

    private animate = () => {
        requestAnimationFrame(this.animate);
        if (!this.isInitialized) return;

        const dt = Math.min(this.clock.getDelta(), 0.03);

        // Step physics at a constant 120Hz rate for solver stability (substepping)
        const physicsTimeStep = 1 / 120;
        let accumulatedTime = dt;
        while (accumulatedTime >= physicsTimeStep) {
            this.physicsWorld.timestep = physicsTimeStep;
            this.physicsWorld.step();
            accumulatedTime -= physicsTimeStep;
        }

        this.renderer.render(this.scene, this.camera);
    }
}
```

### Step 2: Skeleton Mesh Loading & Coordinate Alignment

Load the GLTF character, extract the active bones matching `SOMASkeleton77`, and align the initial bone positions with the rigid body creation offsets.

```typescript
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader';

export interface JointMapping {
    bone: THREE.Bone;
    rigidBody: RAPIER.RigidBody;
    parentBone: THREE.Bone | null;
}

export class CharacterRig {
    public skinnedMesh!: THREE.SkinnedMesh;
    public bones: THREE.Bone[] = [];
    public mappings: Map<string, JointMapping> = new Map();
    private boneNameToIndex: Map<string, number> = new Map();

    constructor(private app: PhysicsSimulationApp) {}

    public async loadModel(url: string): Promise<void> {
        const loader = new GLTFLoader();
        return new Promise((resolve, reject) => {
            loader.load(url, (gltf) => {
                gltf.scene.traverse((node) => {
                    if ((node as THREE.SkinnedMesh).isSkinnedMesh) {
                        this.skinnedMesh = node as THREE.SkinnedMesh;
                    }
                });

                if (!this.skinnedMesh) {
                    reject(new Error("Could not find SkinnedMesh in loaded GLTF file."));
                    return;
                }

                this.skinnedMesh.castShadow = true;
                this.skinnedMesh.receiveShadow = true;
                this.app.physicsWorld;

                const skeleton = this.skinnedMesh.skeleton;
                this.bones = skeleton.bones as THREE.Bone[];

                // Create name to index mapping matching the SOMA77 ordering
                this.bones.forEach((bone, index) => {
                    this.boneNameToIndex.set(bone.name, index);
                });

                this.app.scene.add(gltf.scene);
                resolve();
            }, undefined, reject);
        });
    }
}
```

### Step 3: Creating the Rapier Multibody / Joint ragdoll tree

This step constructs a rigid-body structure mirroring the skeleton hierarchy. To prevent extreme self-collision jittering, we must configure collision group filters so adjacent connected bones (like `LeftArm` and `LeftForeArm`) do not collide with each other.

```typescript
export class HumanoidRagdollBuilder {
    // SOMA77 Joint hierarchy (truncated for readability - full joints detailed in File 1)
    private static HIERARCHY_DEFS: { name: string; parent: string | null; radius: number; height: number; mass: number }[] = [
        { name: "Hips", parent: null, radius: 0.15, height: 0.1, mass: 10.0 },
        { name: "Spine1", parent: "Hips", radius: 0.12, height: 0.15, mass: 8.0 },
        { name: "Spine2", parent: "Spine1", radius: 0.12, height: 0.15, mass: 7.0 },
        { name: "Chest", parent: "Spine2", radius: 0.14, height: 0.2, mass: 10.0 },
        // ... (Repeat for neck, head, limbs)
        { name: "LeftArm", parent: "LeftShoulder", radius: 0.05, height: 0.3, mass: 3.0 },
        { name: "LeftForeArm", parent: "LeftArm", radius: 0.04, height: 0.25, mass: 1.8 },
        { name: "LeftHand", parent: "LeftForeArm", radius: 0.03, height: 0.08, mass: 0.5 },
        // Finger micro joints (using mass-clamping minimum limit of 0.08kg for stability)
        { name: "LeftHandIndex1", parent: "LeftHand", radius: 0.012, height: 0.03, mass: 0.08 },
        { name: "LeftHandIndex2", parent: "LeftHandIndex1", radius: 0.01, height: 0.02, mass: 0.08 }
    ];

    constructor(private rig: CharacterRig, private world: RAPIER.World) {}

    public build(): void {
        const createdBodies: Map<string, RAPIER.RigidBody> = new Map();

        // 1. Setup collision filtering groups
        // Group membership: bit 0. Interaction: bit 1 (collides with everything except its immediate hierarchy)
        const group_membership = 0x00010001;

        HumanoidRagdollBuilder.HIERARCHY_DEFS.forEach((jointDef) => {
            const bone = this.rig.bones.find(b => b.name === jointDef.name);
            if (!bone) return;

            // Get initial world position/orientation from Three.js Bone Matrix
            const worldPosition = new THREE.Vector3();
            const worldQuaternion = new THREE.Quaternion();
            const worldScale = new THREE.Vector3();
            bone.matrixWorld.decompose(worldPosition, worldQuaternion, worldScale);

            // 2. Create Rapier Rigid Body description
            const isRoot = jointDef.parent === null;
            const bodyDesc = isRoot
                ? RAPIER.RigidBodyDesc.dynamic() // Root can move freely
                : RAPIER.RigidBodyDesc.dynamic();

            bodyDesc.setTranslation(worldPosition.x, worldPosition.y, worldPosition.z);
            bodyDesc.setRotation({ x: worldQuaternion.x, y: worldQuaternion.y, z: worldQuaternion.z, w: worldQuaternion.w });
            bodyDesc.setAdditionalMass(jointDef.mass);

            const body = this.world.createRigidBody(bodyDesc);
            createdBodies.set(jointDef.name, body);

            // 3. Create Collider matching bone volume (Capsules are optimal for limbs)
            const colliderDesc = RAPIER.ColliderDesc.capsule(jointDef.height / 2, jointDef.radius);
            colliderDesc.setCollisionGroups(group_membership);
            this.world.createCollider(colliderDesc, body);

            // 4. Link parent-child joints with physical limits and motors
            if (jointDef.parent) {
                const parentBody = createdBodies.get(jointDef.parent);
                const parentBone = this.rig.bones.find(b => b.name === jointDef.parent);

                if (parentBody && parentBone) {
                    // Compute relative local anchor position relative to parent world matrix
                    const parentWorldPos = new THREE.Vector3();
                    parentBone.getWorldPosition(parentWorldPos);

                    const localAnchorChild = { x: 0, y: -jointDef.height / 2, z: 0 };
                    const localAnchorParentVec = worldPosition.clone().sub(parentWorldPos);
                    const localAnchorParent = { x: localAnchorParentVec.x, y: localAnchorParentVec.y, z: localAnchorParentVec.z };

                    // Determine joint type (Spherical for multi-DoF, Revolute/Hinge for knees/elbows)
                    const isRevolute = jointDef.name.includes("Knee") || jointDef.name.includes("Shin") || jointDef.name.includes("Elbow") || jointDef.name.includes("ForeArm");

                    let jointParams: RAPIER.JointData;
                    if (isRevolute) {
                        // Revolute Joint around local X axis
                        jointParams = RAPIER.JointData.revolute(
                            localAnchorParent,
                            localAnchorChild,
                            { x: 1, y: 0, z: 0 }
                        );
                        // Apply joint angular limits (e.g. Elbow limit is 0 to 135 degrees)
                        (jointParams as RAPIER.RevoluteJointData).limitsEnabled = true;
                        (jointParams as RAPIER.RevoluteJointData).limits = [0.0, 2.35];
                    } else {
                        // Spherical Ball Joint
                        jointParams = RAPIER.JointData.spherical(localAnchorParent, localAnchorChild);
                    }

                    // Attach joint constraints to world
                    const impJoint = this.world.createImpulseJoint(jointParams, parentBody, body, true);

                    // Configure PD Joint Motor parameters
                    const isFinger = jointDef.name.includes("Hand") && !jointDef.name.endsWith("Hand");
                    const stiffness = isFinger ? 5.0 : 250.0;
                    const damping = isFinger ? 0.25 : 25.0;

                    if (isRevolute) {
                        const revJoint = impJoint as RAPIER.RevoluteJoint;
                        revJoint.configureMotorModel(RAPIER.MotorModel.AccelerationBased);
                        revJoint.configureMotor(0, stiffness, damping);
                    } else {
                        const sphJoint = impJoint as RAPIER.SphericalJoint;
                        sphJoint.configureMotorModel(RAPIER.MotorModel.AccelerationBased);
                        // Configures all three axes of rotation for spherical joint
                        sphJoint.configureMotorPositions(stiffness, damping);
                    }
                }
            }

            // Register within character mapping structure
            this.rig.mappings.set(jointDef.name, {
                bone: bone,
                rigidBody: body,
                parentBone: bone.parent as THREE.Bone || null
            });
        });
    }
}
```

### Step 4: Proportional-Derivative (PD) Joint Motor Control Loop

To feed the generated Kimodo output sequence into Rapier, the physical motors must be updated each timestep with target orientations.

```typescript
export interface KinematicFrame {
    // Parent-relative joint rotations (SOMA77 joint order matches Bone indices)
    local_rot_mats: Float32Array; // Flattened shape [77, 3, 3] or [77, 9]
    root_positions: { x: number; y: number; z: number };
}

export class PhysicsMotionTracker {
    constructor(private rig: CharacterRig, private world: RAPIER.World) {}

    /**
     * Drives the physical joints of the Ragdoll to follow the Kinematic target frame.
     * @param frame Desired kinematic target pose.
     */
    public trackKinematicFrame(frame: KinematicFrame): void {
        this.rig.mappings.forEach((mapping, jointName) => {
            const boneIndex = this.rig.bones.indexOf(mapping.bone);
            if (boneIndex === -1) return;

            // Extract target local rotation for this joint from the continuous array
            const rotOffset = boneIndex * 9;
            const r = frame.local_rot_mats;

            // Build target rotation matrix
            const targetMatrix = new THREE.Matrix4().set(
                r[rotOffset],     r[rotOffset + 1], r[rotOffset + 2], 0,
                r[rotOffset + 3], r[rotOffset + 4], r[rotOffset + 5], 0,
                r[rotOffset + 6], r[rotOffset + 7], r[rotOffset + 8], 0,
                0,                0,                0,                1
            );

            const targetQuat = new THREE.Quaternion().setFromRotationMatrix(targetMatrix);

            // Handle Root (Hips) translation explicitly
            if (jointName === "Hips") {
                // If the root is fully kinematic, we set its velocity directly to match the path
                const currentPos = mapping.rigidBody.translation();
                const targetPos = frame.root_positions;

                const dx = targetPos.x - currentPos.x;
                const dy = targetPos.y - currentPos.y;
                const dz = targetPos.z - currentPos.z;

                // Simple P controller for root translation tracking
                const kp_trans = 50.0;
                mapping.rigidBody.setLinvel({ x: dx * kp_trans, y: dy * kp_trans, z: dz * kp_trans }, true);
                mapping.rigidBody.setAngvel({ x: 0, y: 0, z: 0 }, true);
                return;
            }

            // Otherwise, get the corresponding impulse joint connected to the parent body
            const body = mapping.rigidBody;

            // Query Rapier constraints on this body and configure motors directly
            const parentJoint = body.joints()[0]; // Multibody connection
            if (parentJoint) {
                // Determine joint interface type
                if (parentJoint.isRevolute()) {
                    const revJoint = parentJoint as RAPIER.RevoluteJoint;
                    // Project 3D target orientation onto the hinge axis of the revolute joint (Euler angles)
                    const euler = new THREE.Euler().setFromQuaternion(targetQuat, 'XYZ');
                    const targetAngle = euler.x; // Revolute axis is mapped on X
                    revJoint.setMotorTargetPosition(targetAngle);
                } else if (parentJoint.isSpherical()) {
                    const sphJoint = parentJoint as RAPIER.SphericalJoint;
                    sphJoint.setMotorTargetPosition({
                        x: targetQuat.x,
                        y: targetQuat.y,
                        z: targetQuat.z,
                        w: targetQuat.w
                    });
                }
            }
        });
    }
}
```

### Step 5: The Sync/Render Loop Bridge

Once Rapier steps, the global transforms of the rigid bodies are read, converted back to relative local matrices, and applied directly to the Three.js bones.

```typescript
export class CoordinateSpaceSyncBridge {
    constructor(private rig: CharacterRig) {}

    /**
     * Converts absolute world transforms from Rapier back to relative parent-space matrices
     * and updates the Three.js skinned armature.
     */
    public synchronizeBones(): void {
        const rootMapping = this.rig.mappings.get("Hips");
        if (!rootMapping) return;

        // Pre-allocate temporary matrices to reduce garbage collection overhead in the animation loop
        const tempParentInverse = new THREE.Matrix4();
        const tempWorldMatrix = new THREE.Matrix4();
        const tempLocalMatrix = new THREE.Matrix4();

        // Recursively compute parent relative matrices from root to fingertips
        this.rig.mappings.forEach((mapping, jointName) => {
            const body = mapping.rigidBody;
            const bone = mapping.bone;

            const t = body.translation();
            const q = body.rotation();

            // Set temporary absolute world transform matrix of the rigid body
            tempWorldMatrix.compose(
                new THREE.Vector3(t.x, t.y, t.z),
                new THREE.Quaternion(q.x, q.y, q.z, q.w),
                new THREE.Vector3(1, 1, 1) // Scale is uniform
            );

            if (mapping.parentBone && this.rig.mappings.has(mapping.parentBone.name)) {
                // If joint has a physical parent, compute: Local_B = (World_Parent)^-1 * World_B
                const parentMapping = this.rig.mappings.get(mapping.parentBone.name)!;
                const parentT = parentMapping.rigidBody.translation();
                const parentQ = parentMapping.rigidBody.rotation();

                tempParentInverse.compose(
                    new THREE.Vector3(parentT.x, parentT.y, parentT.z),
                    new THREE.Quaternion(parentQ.x, parentQ.y, parentQ.z, parentQ.w),
                    new THREE.Vector3(1, 1, 1)
                ).invert();

                tempLocalMatrix.multiplyMatrices(tempParentInverse, tempWorldMatrix);
            } else {
                // Root bone: local matrix is the world matrix directly
                tempLocalMatrix.copy(tempWorldMatrix);
            }

            // Extract position, quaternion, and scale back to Three.js Bone properties
            tempLocalMatrix.decompose(bone.position, bone.quaternion, bone.scale);
        });

        // Manually trigger Three.js skeletal matrix update
        this.rig.skinnedMesh.skeleton.update();
    }
}
```

---

## 3. High-Performance and Production Best Practices

### 3.1 Web Workers Implementation (Multi-threading)

Running a 77-joint physics character at $120\,\text{Hz} - 240\,\text{Hz}$ alongside real-time WebGL rendering can saturate a single main thread. Moving Rapier calculations to a **Web Worker** keeps the frame rate smooth and stable.

1.  **Main Thread**: Listens to input, renders the scene at $60\,\text{Hz}/120\,\text{Hz}$ via `requestAnimationFrame`, and handles asset loading.
2.  **Worker Thread**: Loads Rapier, maintains the physical loop at a strict interval, and receives targets.
3.  **Synchronization**: The worker postMessages a flat, optimized `Float32Array` containing the position and rotation coordinates `[TranslationX, Y, Z, QuatX, Y, Z, W]` for all bodies. Main thread unpacks this directly into the bone transform buffers.

### 3.2 Selective Collision Filtering

A common failure mode in humanoid ragdoll setup is self-intersection causing joint explosion. Adjacent bodies must be excluded from collision tests.
- **Rule**: Hand colliders must never intersect with fingers. Arm colliders must ignore forearms.
- **Rapier Implementation**: Configure collision groups utilizing bitwise mask flags (`ColliderDesc.setCollisionGroups(membership, filter)`). Create specific interaction groups:
  ```typescript
  // Limbs collide with environment (bit 0) but ignore each other (bit 1)
  const membership = 0x0001; // Belongs to group 1
  const filter = 0xFFFD;     // Collides with everything except group 2 (bit 1 cleared)
  ```

### 3.3 Optional React Three Fiber (R3F) Integration

If you wish to wrap this TypeScript implementation inside a React Three Fiber and `@react-three/rapier` structure later, utilize the `<RigidBody>` wrapper. However, note that `@react-three/rapier`'s auto-sync model is built for independent rigid bodies. For a complex 77-joint multibody skeleton:
1.  Set the outer `<RigidBody colliders={false} type="dynamic">` on the root node (Hips).
2.  Maintain manual bone linkages inside an `onBeforeRender` or `useFrame` react hook, bypassing the declarative component state wrapper for parent-child bone-to-joint operations to maintain rendering speed.
