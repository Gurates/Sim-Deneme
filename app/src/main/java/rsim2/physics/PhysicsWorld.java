package rsim2.physics;

import org.joml.Matrix4f;
import org.joml.Quaternionf;
import org.joml.Vector3f;
import org.lwjgl.system.MemoryStack;
import physx.PxTopLevelFunctions;
import physx.common.PxQuat;
import physx.common.PxTransform;
import physx.common.PxVec3;
import physx.extensions.PxRigidActorExt;
import physx.extensions.PxRigidBodyExt;
import physx.geometry.PxConvexMesh;
import physx.geometry.PxConvexMeshGeometry;
import physx.geometry.PxMeshScale;
import physx.geometry.PxPlaneGeometry;
import physx.physics.*;
import rsim2.collision.CollisionShape;
import rsim2.collision.CompoundShape;
import rsim2.collision.GraspZone;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import java.util.*;

public class PhysicsWorld implements rsim2.scene.ObjectInteractionController.ContactQuery {
    public static final float FIXED_DT = 1f / 240f;
    private static final int MAX_SUBSTEPS = 8;

    static final int GROUP_GROUND = 1, GROUP_ROBOT = 2, GROUP_OBJECT = 4, GROUP_HELD = 8;
    private static final int MASK_ROBOT = GROUP_OBJECT;
    private static final int MASK_OBJECT = GROUP_GROUND | GROUP_ROBOT | GROUP_OBJECT | GROUP_HELD;
    private static final int MASK_HELD = GROUP_GROUND | GROUP_OBJECT;
    private static final int MASK_GROUND = GROUP_OBJECT | GROUP_HELD;

    private boolean enabled = true;
    private boolean robotGravity = false;
    private float objectDensity = 500f;
    private float robotDensity = 800f;
    private float staticFriction = 0.8f;
    private float dynamicFriction = 0.6f;
    private float driveStiffness = 1500f;
    private float driveDamping = 80f;
    private float jointTorqueFactor = 2f;
    private float jawTorqueFactor = 0.05f;
    private float armWeightTorque;
    private int settingsVersion;

    private PxScene scene;
    private PxMaterial material;
    private final List<PxActor> actors = new ArrayList<>();
    private final List<PxArticulationReducedCoordinate> articulations = new ArrayList<>();
    private final Map<List<Object>, PxConvexMesh> convexCache = new HashMap<>();
    private final Set<List<Object>> usedConvexKeys = new HashSet<>();
    private final Map<SceneNode, Body> bodies = new IdentityHashMap<>();
    private final List<Robot> robots = new ArrayList<>();
    private SceneNode builtRoot;
    private long signature;
    private float metersPerUnit = 1f;
    private float accumulator;
    private boolean snapRequested;
    private long lastStepNanos;
    private int lastSubsteps;
    private int rebuildCount;

    private static final int REPORT_FLAGS = PxPairFlagEnum.eNOTIFY_TOUCH_FOUND.value | PxPairFlagEnum.eNOTIFY_TOUCH_LOST.value;
    private final Map<Long, SceneNode> shapeNodes = new HashMap<>();
    private final Map<ShapePair, Contact> contacts = new HashMap<>();
    private ContactListener listener;
    private final Map<Joint, Float> measuredAngles = new IdentityHashMap<>();
    private SceneNode frozen;

    private record ShapePair(long a, long b) {
        static ShapePair of(long x, long y) { return x < y ? new ShapePair(x, y) : new ShapePair(y, x); }
    }

    public record Contact(SceneNode a, SceneNode b) {}

    private final class ContactListener extends PxSimulationEventCallbackImpl {
        @Override
        public void onContact(PxContactPairHeader header, PxContactPair pairs, int count) {
            for (int i = 0; i < count; i++) {
                PxContactPair pair = PxContactPair.arrayGet(pairs.getAddress(), i);
                long s0 = pair.getShapes(0).getAddress(), s1 = pair.getShapes(1).getAddress();
                ShapePair key = ShapePair.of(s0, s1);
                PxPairFlags events = pair.getEvents();
                if (events.isSet(PxPairFlagEnum.eNOTIFY_TOUCH_LOST)) {
                    contacts.remove(key);
                } else if (events.isSet(PxPairFlagEnum.eNOTIFY_TOUCH_FOUND)) {
                    SceneNode a = shapeNodes.get(s0), b = shapeNodes.get(s1);
                    if (a != null && b != null) contacts.put(key, new Contact(a, b));
                }
            }
        }
    }

    private static final class Body {
        final SceneNode node;
        final PxRigidDynamic actor;
        final boolean kinematic;
        final Vector3f lastPos = new Vector3f();
        final Quaternionf lastRot = new Quaternionf();
        final Vector3f writtenLocalPos = new Vector3f();
        final Quaternionf writtenLocalRot = new Quaternionf();
        SceneNode writtenParent;

        void rememberLocal() {
            writtenLocalPos.set(node.getLocalPosition());
            writtenLocalRot.set(node.getLocalRotation());
            writtenParent = node.getParent();
        }

        boolean movedExternally() {
            return node.getParent() != writtenParent || !node.getLocalPosition().equals(writtenLocalPos)
                    || !node.getLocalRotation().equals(writtenLocalRot);
        }

        Body(SceneNode node, PxRigidDynamic actor, boolean kinematic) {
            this.node = node;
            this.actor = actor;
            this.kinematic = kinematic;
        }
    }

    private static final class Robot {
        final SceneNode root;
        final PxArticulationReducedCoordinate articulation;
        final List<DrivenJoint> joints = new ArrayList<>();
        final Vector3f lastRootPos = new Vector3f();
        final Quaternionf lastRootRot = new Quaternionf();
        float weightMoment;
        final List<PxArticulationLink> links = new ArrayList<>();

        Robot(SceneNode root, PxArticulationReducedCoordinate articulation) {
            this.root = root;
            this.articulation = articulation;
        }
    }

    private static final class DrivenJoint {
        final Joint joint;
        final PxArticulationJointReducedCoordinate px;
        float previousTarget;
        float target;
        float lastMeasured;
        float written = Float.NaN;
        final boolean jaw;

        DrivenJoint(Joint joint, PxArticulationJointReducedCoordinate px, boolean jaw) {
            this.joint = joint;
            this.px = px;
            this.jaw = jaw;
        }
    }

    public static boolean isAvailable() {
        return PhysX.get() != null;
    }

    public void update(SceneNode root, List<Joint> joints, float frameDt, float groundY) {
        if (!enabled || root == null || PhysX.get() == null) {
            destroyScene();
            return;
        }
        long sig = signature(root, joints, groundY);
        if (scene == null || root != builtRoot || sig != signature) {
            rebuild(root, joints, groundY);
            signature = sig;
            snapRequested = true;
        }

        accumulator += Math.min(Math.max(frameDt, 0f), 0.1f);
        int substeps = (int) (accumulator / FIXED_DT);
        if (substeps > MAX_SUBSTEPS) {
            substeps = MAX_SUBSTEPS;
            accumulator = 0;
        } else {
            accumulator -= substeps * FIXED_DT;
        }
        pushScene(frameDt);
        lastSubsteps = substeps;
        if (substeps == 0) {
            pullScene();
            return;
        }

        long start = System.nanoTime();
        try (MemoryStack stack = MemoryStack.stackPush()) {
            for (int i = 1; i <= substeps; i++) {
                float t = (float) i / substeps;
                for (Robot robot : robots) {
                    for (DrivenJoint dj : robot.joints) {
                        dj.px.setDriveTarget(PxArticulationAxisEnum.eTWIST, dj.previousTarget + (dj.target - dj.previousTarget) * t);
                    }
                }
                for (Body body : bodies.values()) {
                    if (!body.kinematic) continue;
                    Vector3f p = new Vector3f();
                    Quaternionf q = new Quaternionf();
                    unscaledWorld(body.node, p, q);
                    Vector3f from = new Vector3f(body.lastPos);
                    Quaternionf fromQ = new Quaternionf(body.lastRot);
                    from.lerp(p, t);
                    fromQ.slerp(q, t);
                    body.actor.setKinematicTarget(pose(stack, from, fromQ));
                }
                scene.simulate(FIXED_DT);
                scene.fetchResults(true);
            }
        }
        lastStepNanos = System.nanoTime() - start;
        pullScene();
    }

    public void setFrozen(SceneNode object) {
        frozen = object;
    }

    public void beginFrame() {
        for (Robot robot : robots) {
            for (DrivenJoint dj : robot.joints) {
                if (!Float.isNaN(dj.written) && dj.joint.getCurrentAngleRadians() == dj.written) {
                    dj.joint.setAngle(dj.target);
                }
            }
        }
    }

    public void requestSnap() {
        snapRequested = true;
    }

    public void dispose() {
        destroyScene();
        for (PxConvexMesh mesh : convexCache.values()) if (mesh != null) mesh.release();
        convexCache.clear();
        if (listener != null) listener.destroy();
        listener = null;
    }

    private void pushScene(float frameDt) {
        try (MemoryStack stack = MemoryStack.stackPush()) {
            Vector3f p = new Vector3f();
            Quaternionf q = new Quaternionf();
            for (Robot robot : robots) {
                unscaledWorld(robot.root, p, q);
                if (moved(p, q, robot.lastRootPos, robot.lastRootRot)) {
                    robot.articulation.setRootGlobalPose(pose(stack, p, q));
                    robot.lastRootPos.set(p);
                    robot.lastRootRot.set(q);
                }
                for (DrivenJoint dj : robot.joints) {
                    float commanded = dj.joint.getCurrentAngleRadians();
                    if (snapRequested) {
                        dj.px.setJointPosition(PxArticulationAxisEnum.eTWIST, commanded);
                        dj.px.setJointVelocity(PxArticulationAxisEnum.eTWIST, 0);
                        dj.previousTarget = commanded;
                    } else {
                        dj.previousTarget = dj.target;
                    }
                    dj.target = commanded;
                    if (snapRequested) dj.lastMeasured = commanded;
                    float limit = Math.max(1f, dj.joint.getMaxSpeed() * 4f);
                    float velocity = frameDt > 1e-5f ? (dj.target - dj.previousTarget) / frameDt : 0f;
                    dj.px.setDriveVelocity(PxArticulationAxisEnum.eTWIST, Math.max(-limit, Math.min(limit, velocity)));
                }
                robot.articulation.wakeUp();
            }
            snapRequested = false;

            for (Body body : bodies.values()) {
                if (body.kinematic) continue;
                if (body.node == frozen || body.movedExternally()) {
                    unscaledWorld(body.node, p, q);
                    body.actor.setGlobalPose(pose(stack, p, q));
                    body.actor.setLinearVelocity(PxVec3.createAt(stack, MemoryStack::nmalloc, 0, 0, 0));
                    body.actor.setAngularVelocity(PxVec3.createAt(stack, MemoryStack::nmalloc, 0, 0, 0));
                    body.actor.wakeUp();
                    body.lastPos.set(p);
                    body.lastRot.set(q);
                    body.rememberLocal();
                }
            }
        }
    }

    private void pullScene() {
        for (Robot robot : robots) {
            for (DrivenJoint dj : robot.joints) {
                float measured = dj.px.getJointPosition(PxArticulationAxisEnum.eTWIST);
                if (!Float.isFinite(measured)) continue;
                dj.joint.setAngle(measured);
                dj.written = dj.joint.getCurrentAngleRadians();
                dj.lastMeasured = measured;
                measuredAngles.put(dj.joint, measured);
            }
        }
        Vector3f p = new Vector3f();
        Quaternionf q = new Quaternionf();
        for (Body body : bodies.values()) {
            if (body.kinematic) {
                unscaledWorld(body.node, body.lastPos, body.lastRot);
                continue;
            }
            if (body.node == frozen || body.actor.isSleeping()) continue;
            PxTransform t = body.actor.getGlobalPose();
            PxVec3 tp = t.getP();
            PxQuat tq = t.getQ();
            p.set(tp.getX(), tp.getY(), tp.getZ());
            q.set(tq.getX(), tq.getY(), tq.getZ(), tq.getW()).normalize();
            if (!p.isFinite() || !Float.isFinite(q.w)) continue;
            setUnscaledWorld(body.node, p, q);
            unscaledWorld(body.node, body.lastPos, body.lastRot);
            body.rememberLocal();
        }
    }

    private void rebuild(SceneNode root, List<Joint> joints, float groundY) {
        destroyScene();
        rebuildCount++;
        PhysX px = PhysX.get();
        PxPhysics physics = px.physics();
        builtRoot = root;
        Float mpu = root.getMetersPerSceneUnit();
        metersPerUnit = mpu != null && mpu > 0 ? mpu : 1f;
        accumulator = 0;
        usedConvexKeys.clear();

        try (MemoryStack stack = MemoryStack.stackPush()) {
            PxSceneDesc desc = new PxSceneDesc(physics.getTolerancesScale());
            desc.setGravity(PxVec3.createAt(stack, MemoryStack::nmalloc, 0, -9.81f / metersPerUnit, 0));
            desc.setCpuDispatcher(px.dispatcher());
            desc.setFilterShader(PxTopLevelFunctions.DefaultFilterShader());
            desc.setSolverType(PxSolverTypeEnum.eTGS);
            if (listener == null) listener = new ContactListener();
            desc.setSimulationEventCallback(listener);
            scene = physics.createScene(desc);
            desc.destroy();
            material = physics.createMaterial(staticFriction, dynamicFriction, 0f);

            PxRigidStatic ground = physics.createRigidStatic(pose(stack, new Vector3f(0, groundY, 0),
                    new Quaternionf().rotationZ((float) Math.PI / 2)));
            PxShape groundShape = PxRigidActorExt.createExclusiveShape(ground,
                    PxPlaneGeometry.createAt(stack, MemoryStack::nmalloc), material, shapeFlags(stack));
            groundShape.setSimulationFilterData(PxFilterData.createAt(stack, MemoryStack::nmalloc, GROUP_GROUND, MASK_GROUND, 0, 0));
            scene.addActor(ground);
            actors.add(ground);
        }

        Map<SceneNode, Joint> drivenJoints = new IdentityHashMap<>();
        if (joints != null) {
            for (Joint j : joints) {
                if (j != null && j.getType() == JointType.REVOLUTE && j.getChildNode() != null && j.getChildNode().isRobotPart()) {
                    drivenJoints.put(j.getChildNode(), j);
                }
            }
        }
        Set<Joint> jaws = Collections.newSetFromMap(new IdentityHashMap<>());
        try {
            for (GraspZone zone : GraspZone.find(root, joints)) jaws.addAll(zone.getJaws());
        } catch (RuntimeException ignored) {
        }
        for (SceneNode child : root.getChildren()) {
            if (child.isRobotPart()) buildRobot(child, drivenJoints, jaws);
        }
        for (SceneNode object : ObjectInteractionController.objects(root)) buildObject(object);

        convexCache.entrySet().removeIf(e -> {
            if (usedConvexKeys.contains(e.getKey())) return false;
            if (e.getValue() != null) e.getValue().release();
            return true;
        });
    }

    private void buildRobot(SceneNode robotRoot, Map<SceneNode, Joint> drivenJoints, Set<Joint> jaws) {
        PxPhysics physics = PhysX.get().physics();
        PxArticulationReducedCoordinate art = physics.createArticulationReducedCoordinate();
        art.setArticulationFlag(PxArticulationFlagEnum.eFIX_BASE, true);
        art.setArticulationFlag(PxArticulationFlagEnum.eDISABLE_SELF_COLLISION, true);
        art.setSolverIterationCounts(32, 4);
        SceneNode baseNode = drivenJoints.containsKey(robotRoot) ? robotRoot.getParent() : robotRoot;
        Robot robot = new Robot(baseNode, art);
        if (baseNode == robotRoot) {
            buildLink(robot, robotRoot, null, null, drivenJoints, jaws);
        } else {
            Vector3f bp = new Vector3f();
            Quaternionf bq = new Quaternionf();
            unscaledWorld(baseNode, bp, bq);
            PxArticulationLink base;
            try (MemoryStack stack = MemoryStack.stackPush()) {
                base = art.createLink(null, pose(stack, bp, bq));
            }
            base.setName(baseNode.getId() + "_base");
            setMass(base, false, robotDensity);
            buildLink(robot, robotRoot, base, baseNode, drivenJoints, jaws);
        }
        robot.weightMoment = weightMoment(robot.links, baseNode);
        armWeightTorque = robot.weightMoment * metersPerUnit * metersPerUnit;
        try (MemoryStack stack = MemoryStack.stackPush()) {
            for (DrivenJoint dj : robot.joints) {
                float effort = Math.max(1e-6f, robot.weightMoment * (dj.jaw ? jawTorqueFactor : jointTorqueFactor));
                PxPerformanceEnvelope envelope = PxPerformanceEnvelope.createAt(stack, MemoryStack::nmalloc, effort, 1e6f, 0f, 0f);
                dj.px.setDriveParams(PxArticulationAxisEnum.eTWIST, PxArticulationDrive.createAt(stack, MemoryStack::nmalloc,
                        driveStiffness, driveDamping, envelope, PxArticulationDriveTypeEnum.eACCELERATION));
            }
        }
        scene.addArticulation(art);
        articulations.add(art);
        for (DrivenJoint dj : robot.joints) {
            float angle = dj.joint.getCurrentAngleRadians();
            dj.px.setJointPosition(PxArticulationAxisEnum.eTWIST, angle);
            dj.px.setDriveTarget(PxArticulationAxisEnum.eTWIST, angle);
            dj.previousTarget = dj.target = dj.lastMeasured = angle;
        }
        unscaledWorld(baseNode, robot.lastRootPos, robot.lastRootRot);
        robots.add(robot);
    }

    private float weightMoment(List<PxArticulationLink> links, SceneNode baseNode) {
        Vector3f base = new Vector3f(), q = new Vector3f();
        unscaledWorld(baseNode, base, new Quaternionf());
        float g = 9.81f / metersPerUnit, moment = 0f;
        for (PxArticulationLink link : links) {
            PxTransform pose = link.getGlobalPose();
            PxVec3 com = link.getCMassLocalPose().getP();
            Quaternionf rot = new Quaternionf(pose.getQ().getX(), pose.getQ().getY(), pose.getQ().getZ(), pose.getQ().getW());
            rot.transform(q.set(com.getX(), com.getY(), com.getZ()));
            q.add(pose.getP().getX(), pose.getP().getY(), pose.getP().getZ());
            moment += link.getMass() * g * q.distance(base);
        }
        return moment;
    }

    private void buildLink(Robot robot, SceneNode linkNode, PxArticulationLink parentLink, SceneNode parentLinkNode,
                           Map<SceneNode, Joint> drivenJoints, Set<Joint> jaws) {
        Vector3f lp = new Vector3f();
        Quaternionf lq = new Quaternionf();
        unscaledWorld(linkNode, lp, lq);
        PxArticulationLink link;
        try (MemoryStack stack = MemoryStack.stackPush()) {
            link = robot.articulation.createLink(parentLink, pose(stack, lp, lq));
        }
        link.setName(linkNode.getId());
        robot.links.add(link);
        link.setActorFlag(PxActorFlagEnum.eDISABLE_GRAVITY, !robotGravity);

        Matrix4f linkInverse = new Matrix4f().translationRotate(lp, lq).invert();
        List<SceneNode> childLinks = new ArrayList<>();
        Deque<SceneNode> stack = new ArrayDeque<>();
        stack.push(linkNode);
        int shapes = 0;
        while (!stack.isEmpty()) {
            SceneNode node = stack.pop();
            if (node != linkNode && drivenJoints.containsKey(node)) {
                childLinks.add(node);
                continue;
            }
            Matrix4f toLink = new Matrix4f(linkInverse).mul(node.getWorldTransform());
            if (attachShapes(link, node, node, toLink, GROUP_ROBOT, MASK_ROBOT)) shapes++;
            for (SceneNode child : node.getChildren()) if (child.isRobotPart()) stack.push(child);
        }
        setMass(link, shapes > 0, robotDensity);

        if (parentLink != null) {
            Joint joint = drivenJoints.get(linkNode);
            PxArticulationJointReducedCoordinate pj = link.getInboundJoint();
            configureJoint(pj, joint, linkNode, parentLinkNode);
            robot.joints.add(new DrivenJoint(joint, pj, jaws.contains(joint)));
        }
        for (SceneNode child : childLinks) buildLink(robot, child, link, linkNode, drivenJoints, jaws);
    }

    private void configureJoint(PxArticulationJointReducedCoordinate pj, Joint joint, SceneNode childNode,
                                SceneNode parentLinkNode) {
        Vector3f pp = new Vector3f(), cp = new Vector3f();
        Quaternionf pq = new Quaternionf(), cq = new Quaternionf();
        unscaledWorld(parentLinkNode, pp, pq);
        unscaledWorld(childNode, cp, cq);
        Matrix4f rel = new Matrix4f().translationRotate(pp, pq).invert().mul(new Matrix4f().translationRotate(cp, cq));
        Vector3f relPos = rel.getTranslation(new Vector3f());
        Quaternionf relRot = rotationOf(rel, new Quaternionf());

        Vector3f axis = new Vector3f(joint.getAxis()).normalize();
        Quaternionf toAxis = new Quaternionf().rotationTo(1, 0, 0, axis.x, axis.y, axis.z);
        float angle = joint.getCurrentAngleRadians();
        Quaternionf parentRot = new Quaternionf(relRot).rotateAxis(-angle, axis.x, axis.y, axis.z).mul(toAxis);

        float lo = Math.min(joint.getMinLimit(), joint.getMaxLimit());
        float hi = Math.max(joint.getMinLimit(), joint.getMaxLimit());
        try (MemoryStack stack = MemoryStack.stackPush()) {
            pj.setJointType(PxArticulationJointTypeEnum.eREVOLUTE_UNWRAPPED);
            pj.setParentPose(pose(stack, relPos, parentRot));
            pj.setChildPose(pose(stack, new Vector3f(), toAxis));
            if (hi - lo >= 2 * Math.PI - 1e-3) {
                pj.setMotion(PxArticulationAxisEnum.eTWIST, PxArticulationMotionEnum.eFREE);
            } else {
                pj.setMotion(PxArticulationAxisEnum.eTWIST, PxArticulationMotionEnum.eLIMITED);
                pj.setLimitParams(PxArticulationAxisEnum.eTWIST, PxArticulationLimit.createAt(stack, MemoryStack::nmalloc, lo, hi));
            }
            pj.setMaxJointVelocity(PxArticulationAxisEnum.eTWIST, Math.max(10f, joint.getMaxSpeed() * 4f));
        }
    }

    private void buildObject(SceneNode object) {
        PxPhysics physics = PhysX.get().physics();
        boolean held = false;
        for (SceneNode n = object.getParent(); n != null; n = n.getParent()) {
            if (n.isRobotPart() && n.getParent() != null) held = true;
        }
        boolean kinematic = held || object.isPhysicsStatic();
        Vector3f p = new Vector3f();
        Quaternionf q = new Quaternionf();
        unscaledWorld(object, p, q);
        PxRigidDynamic actor;
        try (MemoryStack stack = MemoryStack.stackPush()) {
            actor = physics.createRigidDynamic(pose(stack, p, q));
        }
        actor.setName(object.getId());
        Matrix4f inverse = new Matrix4f().translationRotate(p, q).invert();
        int group = held ? GROUP_HELD : GROUP_OBJECT;
        int mask = held ? MASK_HELD : MASK_OBJECT;
        int shapes = 0;
        Deque<SceneNode> stack = new ArrayDeque<>();
        stack.push(object);
        while (!stack.isEmpty()) {
            SceneNode node = stack.pop();
            if (attachShapes(actor, node, object, new Matrix4f(inverse).mul(node.getWorldTransform()), group, mask)) shapes++;
            for (SceneNode child : node.getChildren()) stack.push(child);
        }
        if (shapes == 0) {
            actor.release();
            return;
        }
        setMass(actor, true, objectDensity);
        actor.setRigidBodyFlag(PxRigidBodyFlagEnum.eKINEMATIC, kinematic);
        actor.setSolverIterationCounts(8, 2);
        actor.setMaxDepenetrationVelocity(0.5f / metersPerUnit);
        scene.addActor(actor);
        actors.add(actor);
        Body body = new Body(object, actor, kinematic);
        body.lastPos.set(p);
        body.lastRot.set(q);
        body.rememberLocal();
        bodies.put(object, body);
    }

    private boolean attachShapes(PxRigidActor actor, SceneNode node, SceneNode reported, Matrix4f toBody, int group, int mask) {
        if (node.getCollisionShape() instanceof CompoundShape compound && !compound.isEmpty()) {
            return attachCompound(actor, node, reported, compound, toBody, group, mask);
        }
        return attachConvex(actor, node, reported, convexFor(node), toBody, group, mask);
    }

    private boolean attachCompound(PxRigidActor actor, SceneNode node, SceneNode reported, CompoundShape compound,
                                   Matrix4f toBody, int group, int mask) {
        boolean attached = false;
        for (CompoundShape.Entry entry : compound.getChildren()) {
            Matrix4f m = new Matrix4f(toBody).mul(entry.getLocalTransform());
            CollisionShape child = entry.getShape();
            if (child instanceof CompoundShape nested) {
                attached |= attachCompound(actor, node, reported, nested, m, group, mask);
            } else {
                attached |= attachConvex(actor, node, reported, convexFor(child), m, group, mask);
            }
        }
        return attached;
    }

    private boolean attachConvex(PxRigidActor actor, SceneNode node, SceneNode reported, PxConvexMesh convex,
                                 Matrix4f toBody, int group, int mask) {
        if (convex == null) return false;
        Matrix4f m = new Matrix4f(toBody);
        Vector3f scale = m.getScale(new Vector3f());
        if (m.determinant3x3() < 0) {
            m.scale(-1, 1, 1);
            scale.x = -scale.x;
        }
        Vector3f pos = m.getTranslation(new Vector3f());
        Quaternionf rot = rotationOf(m, new Quaternionf());
        try (MemoryStack stack = MemoryStack.stackPush()) {
            PxMeshScale meshScale = PxMeshScale.createAt(stack, MemoryStack::nmalloc,
                    PxVec3.createAt(stack, MemoryStack::nmalloc, scale.x, scale.y, scale.z),
                    PxQuat.createAt(stack, MemoryStack::nmalloc, 0, 0, 0, 1));
            PxConvexMeshGeometry geometry = PxConvexMeshGeometry.createAt(stack, MemoryStack::nmalloc, convex, meshScale);
            PxShape shape = PxRigidActorExt.createExclusiveShape(actor, geometry, material, shapeFlags(stack));
            if (shape == null) return false;
            shape.setLocalPose(pose(stack, pos, rot));
            shape.setSimulationFilterData(PxFilterData.createAt(stack, MemoryStack::nmalloc, group, mask, REPORT_FLAGS, 0));
            shapeNodes.put(shape.getAddress(), reported);
            shape.setContactOffset(0.002f / metersPerUnit);
            shape.setRestOffset(0f);
            shape.setName(node.getId());
        }
        return true;
    }

    private PxConvexMesh convexFor(SceneNode node) {
        List<Object> key = new ArrayList<>();
        if (node.getCollisionShape() != null) key.add(node.getCollisionShape());
        else node.getMeshes().forEach(m -> { if (m != null) key.add(m); });
        if (key.isEmpty()) return null;
        usedConvexKeys.add(key);
        if (convexCache.containsKey(key)) return convexCache.get(key);
        Matrix4f identity = new Matrix4f();
        float[] points = HullPoints.of(node, identity);
        PxConvexMesh mesh = points == null ? null : PhysX.get().cookConvex(points);
        if (mesh == null) mesh = PhysX.get().cookConvex(HullPoints.boundsBox(node, identity));
        convexCache.put(key, mesh);
        return mesh;
    }

    private PxConvexMesh convexFor(CollisionShape shape) {
        List<Object> key = List.<Object>of(shape);
        usedConvexKeys.add(key);
        if (convexCache.containsKey(key)) return convexCache.get(key);
        PxConvexMesh mesh = PhysX.get().cookConvex(HullPoints.ofShape(shape));
        convexCache.put(key, mesh);
        return mesh;
    }

    private void setMass(PxRigidBody body, boolean hasShapes, float densityKgPerM3) {
        float density = densityKgPerM3 * metersPerUnit * metersPerUnit * metersPerUnit;
        if (hasShapes && PxRigidBodyExt.updateMassAndInertia(body, density) && body.getMass() >= 1e-3f) return;
        try (MemoryStack stack = MemoryStack.stackPush()) {
            float inertia = 1e-5f / (metersPerUnit * metersPerUnit);
            body.setMass(0.01f);
            body.setMassSpaceInertiaTensor(PxVec3.createAt(stack, MemoryStack::nmalloc, inertia, inertia, inertia));
        }
    }

    private void destroyScene() {
        if (scene == null) return;
        for (PxArticulationReducedCoordinate art : articulations) {
            scene.removeArticulation(art);
            art.release();
        }
        for (PxActor actor : actors) {
            scene.removeActor(actor);
            actor.release();
        }
        articulations.clear();
        actors.clear();
        shapeNodes.clear();
        contacts.clear();
        measuredAngles.clear();
        bodies.clear();
        robots.clear();
        scene.release();
        scene = null;
        if (material != null) material.release();
        material = null;
        builtRoot = null;
    }

    private long signature(SceneNode root, List<Joint> joints, float groundY) {
        long h = 17;
        h = h * 31 + settingsVersion;
        h = h * 31 + Float.floatToIntBits(groundY);
        h = h * 31 + Objects.hashCode(root.getMetersPerSceneUnit());
        Deque<SceneNode> stack = new ArrayDeque<>();
        stack.push(root);
        while (!stack.isEmpty()) {
            SceneNode n = stack.pop();
            h = h * 31 + System.identityHashCode(n);
            h = h * 31 + System.identityHashCode(n.getParent());
            h = h * 31 + (n.isRobotPart() ? 1 : 0) + (n.isPhysicsStatic() ? 2 : 0);
            h = h * 31 + System.identityHashCode(n.getCollisionShape());
            for (Object m : n.getMeshes()) h = h * 31 + System.identityHashCode(m);
            Vector3f s = n.getLocalScale();
            h = h * 31 + Float.floatToIntBits(s.x) + 7L * Float.floatToIntBits(s.y) + 13L * Float.floatToIntBits(s.z);
            for (SceneNode c : n.getChildren()) stack.push(c);
        }
        if (joints != null) {
            for (Joint j : joints) {
                h = h * 31 + System.identityHashCode(j);
                if (j == null) continue;
                h = h * 31 + j.getType().ordinal();
                h = h * 31 + Float.floatToIntBits(j.getMinLimit()) + 7L * Float.floatToIntBits(j.getMaxLimit());
                Vector3f a = j.getAxis();
                h = h * 31 + Float.floatToIntBits(a.x) + 7L * Float.floatToIntBits(a.y) + 13L * Float.floatToIntBits(a.z);
            }
        }
        return h;
    }

    private static boolean moved(Vector3f p, Quaternionf q, Vector3f lastP, Quaternionf lastQ) {
        return p.distanceSquared(lastP) > 1e-10f || 1.0 - Math.abs((double) q.dot(lastQ)) > 1e-6;
    }

    static void unscaledWorld(SceneNode node, Vector3f outPos, Quaternionf outRot) {
        Matrix4f world = node.getWorldTransform();
        world.getTranslation(outPos);
        rotationOf(world, outRot);
    }

    static void setUnscaledWorld(SceneNode node, Vector3f pos, Quaternionf rot) {
        Matrix4f desired = new Matrix4f().translationRotate(pos, rot).scale(node.getWorldTransform().getScale(new Vector3f()));
        Matrix4f local = node.getParent() == null ? desired
                : new Matrix4f(node.getParent().getWorldTransform()).invert().mul(desired);
        local.getTranslation(node.getLocalPosition());
        rotationOf(local, node.getLocalRotation());
    }

    static Quaternionf rotationOf(Matrix4f m, Quaternionf dest) {
        return m.getUnnormalizedRotation(dest).normalize();
    }

    private static PxTransform pose(MemoryStack stack, Vector3f p, Quaternionf q) {
        return PxTransform.createAt(stack, MemoryStack::nmalloc,
                PxVec3.createAt(stack, MemoryStack::nmalloc, p.x, p.y, p.z),
                PxQuat.createAt(stack, MemoryStack::nmalloc, q.x, q.y, q.z, q.w));
    }

    private static PxShapeFlags shapeFlags(MemoryStack stack) {
        PxShapeFlags flags = PxShapeFlags.createAt(stack, MemoryStack::nmalloc, (byte) 0);
        flags.raise(PxShapeFlagEnum.eSIMULATION_SHAPE);
        flags.raise(PxShapeFlagEnum.eSCENE_QUERY_SHAPE);
        return flags;
    }


    public Collection<Contact> getContacts() {
        return Collections.unmodifiableCollection(contacts.values());
    }

    @Override
    public float measuredAngle(Joint joint) {
        Float angle = measuredAngles.get(joint);
        return angle == null ? Float.NaN : angle;
    }

    @Override
    public Set<SceneNode> robotNodesTouching(SceneNode object) {
        Set<SceneNode> result = Collections.newSetFromMap(new IdentityHashMap<>());
        for (Contact c : contacts.values()) {
            if (c.a() == object && c.b().isRobotPart()) result.add(c.b());
            else if (c.b() == object && c.a().isRobotPart()) result.add(c.a());
        }
        return result;
    }


    public boolean isEnabled() { return enabled; }
    public void setEnabled(boolean enabled) { this.enabled = enabled; }

    public boolean isRobotGravity() { return robotGravity; }
    public void setRobotGravity(boolean value) { if (robotGravity != value) { robotGravity = value; settingsVersion++; } }

    public float getObjectDensity() { return objectDensity; }
    public void setObjectDensity(float value) { if (value > 0 && value != objectDensity) { objectDensity = value; settingsVersion++; } }

    public float getStaticFriction() { return staticFriction; }
    public float getDynamicFriction() { return dynamicFriction; }
    public void setFriction(float staticF, float dynamicF) {
        staticF = Math.max(0, staticF);
        dynamicF = Math.max(0, Math.min(staticF, dynamicF));
        if (staticF != staticFriction || dynamicF != dynamicFriction) {
            staticFriction = staticF;
            dynamicFriction = dynamicF;
            settingsVersion++;
        }
    }

    public float getDriveStiffness() { return driveStiffness; }
    public float getDriveDamping() { return driveDamping; }
    public void setDriveGains(float stiffness, float damping) {
        if (stiffness > 0 && damping >= 0 && (stiffness != driveStiffness || damping != driveDamping)) {
            driveStiffness = stiffness;
            driveDamping = damping;
            settingsVersion++;
        }
    }

    public float getJointTorqueFactor() { return jointTorqueFactor; }
    public float getJawTorqueFactor() { return jawTorqueFactor; }
    public void setTorqueFactors(float joint, float jaw) {
        if (joint > 0 && jaw > 0 && (joint != jointTorqueFactor || jaw != jawTorqueFactor)) {
            jointTorqueFactor = joint;
            jawTorqueFactor = jaw;
            settingsVersion++;
        }
    }
    public float getArmWeightTorque() { return armWeightTorque; }


    public boolean isRunning() { return scene != null; }
    public int getBodyCount() { return bodies.size(); }
    public int getRobotJointCount() { return robots.stream().mapToInt(r -> r.joints.size()).sum(); }
    public int getArticulationCount() { return robots.size(); }
    public float getLastStepMillis() { return lastStepNanos / 1e6f; }
    public int getLastSubsteps() { return lastSubsteps; }
    public int getRebuildCount() { return rebuildCount; }

    public boolean isKinematic(SceneNode object) {
        Body body = bodies.get(object);
        return body != null && body.kinematic;
    }

    public boolean isSimulated(SceneNode object) {
        return bodies.containsKey(object);
    }
}
