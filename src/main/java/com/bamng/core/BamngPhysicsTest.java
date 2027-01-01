package com.bamng.core;

/**
 * Headless M1–M4 checks.  These run without Minecraft / Vettura so the
 * force solver, anchors, ground and block collision can be verified quickly.
 */
public final class BamngPhysicsTest {
    public static void main(String[] args) {
        testFreeFallGround();
        testAnchoredNode();
        testPlasticAnchorTarget();
        testResetClearsPlasticState();
        testBeamSpringAndDamping();
        testBoxStopsNode();
        testWallFeedbackUsesSoftVelocityOnly();
        testWallPlasticIsPerEvent();
        testNormalWallContactDoesNotDeform();
        testWheelRoleSurvivesPartRenames();
        testStepSideIsWallTopIsGround();
        testTriangleBreaksWithBeam();
        testResetClearsIsolation();
        testDeterminism();
        System.out.println("BamngPhysicsTest OK");
    }

    private static void testFreeFallGround() {
        SoftBodyWorld world = new SoftBodyWorld();
        world.groundY = 0.0;
        SoftNode node = addNode(world, 0.0, 1.0, 0.0, 1.0);
        for (int i = 0; i < 60; i++) {
            world.step(0.05, 20);
        }
        check(!world.hasNaN(), "free fall must stay finite");
        check(Math.abs(node.position.y - node.radius) < 0.01,
                "node must rest on the ground plane, got " + node.position.y);
        check(Math.abs(node.velocity.y) < 0.1, "ground contact must remove downward velocity");
    }

    private static void testAnchoredNode() {
        SoftBodyWorld world = new SoftBodyWorld();
        world.gravityScale = 1.0;
        SoftNode node = addNode(world, 0.0, 1.0, 0.0, 5.8);
        node.anchored = true;
        node.targetX = node.position.x;
        node.targetY = node.position.y;
        node.targetZ = node.position.z;
        node.anchorStiffness = 120_000.0;
        node.anchorDamping = 700.0;
        for (int i = 0; i < 40; i++) {
            world.step(0.05, 20);
        }
        check(!world.hasNaN(), "anchor must stay finite");
        check(node.position.y < 1.0 && node.position.y > 0.995,
                "anchor sag must be sub-millimetre, got " + node.position.y);
    }

    private static void testPlasticAnchorTarget() {
        SoftBodyWorld world = new SoftBodyWorld();
        world.groundY = -10.0;
        SoftNode node = addNode(world, 8.0, 1.0, 0.0, 5.8);
        node.anchored = true;
        node.targetX = 0.0;
        node.targetY = 1.0;
        node.targetZ = 0.0;
        node.plasticX = 0.20;
        node.anchorStiffness = 120_000.0;
        node.anchorDamping = 700.0;
        // The anchor is a spring, not a teleport.  One step must not snap the
        // node to target + plastic; it must stay physical and settle there.
        world.step(0.05, 20);
        check(node.position.x > 0.20 && node.position.x < 8.0,
                "anchor spring must move toward plastic target, got " + node.position.x);

        for (int i = 0; i < 240; i++) {
            world.step(0.05, 20);
        }
        check(Math.abs(node.position.x - 0.20) < 0.01,
                "plastic anchor target must settle once, got " + node.position.x);
        check(!world.hasNaN(), "plastic anchor must remain finite");
    }

    private static void testResetClearsPlasticState() {
        SoftBodyWorld world = new SoftBodyWorld();
        SoftNode node = addNode(world, 0.0, 1.0, 0.0, 1.0);
        node.targetX = 0.0;
        node.targetY = 1.0;
        node.targetZ = 0.0;
        node.plasticX = 0.20;
        node.plasticY = -0.10;
        node.wallDented = true;
        node.wallImpactSpeed = 4.0;
        world.reset();
        check(node.plasticX == 0.0 && node.plasticY == 0.0 && node.plasticZ == 0.0,
                "reset must clear plastic offsets");
        check(!node.wallDented && node.wallImpactSpeed == 0.0,
                "reset must clear pending wall impact state");
        check(Math.abs(node.position.x - node.targetX) < 1.0e-12,
                "reset must restore undeformed target");
    }

    private static void testBeamSpringAndDamping() {
        SoftBodyWorld world = new SoftBodyWorld();
        world.groundY = -10.0;
        SoftNode a = addNode(world, 0.0, 1.0, 0.0, 5.8);
        SoftNode b = addNode(world, 1.0, 1.0, 0.0, 5.8);
        a.anchored = true;
        a.targetX = 0.0;
        a.targetY = 1.0;
        a.targetZ = 0.0;
        b.anchored = true;
        b.targetX = 1.0;
        b.targetY = 1.0;
        b.targetZ = 0.0;
        SoftBeam beam = new SoftBeam(0, 1, 1.0, 1.0, 0.2, 0.85);
        beam.beamSpring = 900_000.0;
        beam.beamDamp = 900.0;
        beam.beamDeform = 30_000.0;
        beam.beamStrength = 90_000.0;
        beam.forceDamage = false;
        world.beams.add(beam);
        world.damage.register(world.beams);
        world.step(0.2, 40);
        check(!world.hasNaN(), "beam must stay finite");
        check(b.position.x > 0.995 && b.position.x < 1.005,
                "beam must hold rest length, got " + b.position.x);
    }

    private static void testBoxStopsNode() {
        SoftBodyWorld world = new SoftBodyWorld();
        world.groundY = -10.0;
        SoftNode node = addNode(world, 0.0, 1.0, 0.0, 5.8);
        node.velocity.x = 2.0;
        world.clearCollisionBoxes();
        world.addCollisionBox(0.5, 0.5, -0.5, 1.5, 1.5, 0.5);
        world.step(0.4, 40);
        check(!world.hasNaN(), "box collision must stay finite");
        check(node.position.x <= 0.5 - node.radius + 0.001,
                "node must stop at the box face, got " + node.position.x);
        check(Math.abs(node.velocity.x) < 0.01, "normal velocity must be removed");
    }

    private static void testWallFeedbackUsesSoftVelocityOnly() {
        // Vettura's rigid hull owns the block contact.  A shell node that has
        // only the rigid follow velocity must not report a second impulse.
        SoftBodyWorld rigid = new SoftBodyWorld();
        rigid.groundY = -10.0;
        rigid.damageUpdateEnabled = true;
        rigid.crashGateArmed = true;
        rigid.addCollisionBox(0.0, 0.0, -1.0, 1.0, 2.0, 1.0);
        SoftNode rigidNode = addNode(rigid, -0.02, 1.0, 0.0, 1.0);
        rigidNode.group0 = "front";
        rigidNode.radius = 0.04;
        rigid.rigidVelX = 20.0;
        rigid.step(0.05, 1);
        check(rigid.lastStepFrontWallContacts > 0,
                "rigid-wall contact must still be detected");
        check(rigid.stepContactImpulseCount() == 0,
                "rigid follow must not be re-applied as shell impulse, count="
                        + rigid.stepContactImpulseCount());

        // A chassis-relative soft velocity is still real momentum and must
        // remain in the shell contact record.
        SoftBodyWorld soft = new SoftBodyWorld();
        soft.groundY = -10.0;
        soft.damageUpdateEnabled = true;
        soft.crashGateArmed = true;
        soft.addCollisionBox(0.0, 0.0, -1.0, 1.0, 2.0, 1.0);
        SoftNode softNode = addNode(soft, -0.02, 1.0, 0.0, 1.0);
        softNode.group0 = "front";
        softNode.radius = 0.04;
        softNode.velocity.x = 5.0;
        soft.step(0.05, 1);
        check(soft.stepContactImpulseCount() == 1,
                "soft wall momentum must still produce one impulse, count="
                        + soft.stepContactImpulseCount());
        SoftBodyWorld.ContactImpulse impulse = soft.stepContactImpulse(0);
        check(Math.abs(impulse.jx + 5.0) < 0.01,
                "soft wall impulse must equal removed momentum, jx=" + impulse.jx);
    }

    private static void testWallPlasticIsPerEvent() {
        // One node held against a wall at 14 m/s for several ticks.  The
        // old per-substep path produced 11.9 m of plastic in one tick; this
        // check pins the permanent crush to the event target.
        SoftBodyWorld world = new SoftBodyWorld();
        world.gravityScale = 0.0;
        world.groundY = -10.0;
        world.damageUpdateEnabled = true;
        world.crashGateArmed = true;
        world.crashApproachSpeed = 14.0;
        world.crashApproachDirX = -1.0;
        world.crashApproachDirZ = 0.0;
        world.addCollisionBox(0.0, 0.0, -1.0, 1.0, 2.0, 1.0);
        SoftNode node = addNode(world, -0.02, 1.0, 0.0, 1.0);
        node.group0 = "front";
        node.radius = 0.04;
        for (int tick = 0; tick < 8; tick++) {
            node.position.x = -0.02;
            node.velocity.x = -14.0;
            world.crashApproachSpeed = 14.0;
            world.step(0.05, 10);
        }
        double plastic = Math.sqrt(node.plasticX * node.plasticX
                + node.plasticY * node.plasticY + node.plasticZ * node.plasticZ);
        // Target for a 14 m/s front hit is 0.050 + 0.0008*196 = 0.207 m.
        // Allow the first event's bake but reject the old metre-scale drift.
        check(plastic < 0.40, "wall plastic must be per-event, got " + plastic);
        check(world.panelPlasticDepth() < 0.40,
                "panel plastic must stay near the event target, got "
                        + world.panelPlasticDepth());
        check(!world.hasNaN(), "wall plastic must stay finite");
    }

    private static void testNormalWallContactDoesNotDeform() {
        // Ordinary driving may touch a horizontal block face while the crash
        // window is closed.  That contact must be elastic: the old first-touch
        // path wrote permanent plastic before the client confirmed any speed
        // loss, which is how a kerb deformed the cab at cruising speed.
        SoftBodyWorld world = new SoftBodyWorld();
        world.gravityScale = 0.0;
        world.groundY = -10.0;
        world.damageUpdateEnabled = false;
        world.crashGateArmed = true;
        world.crashApproachSpeed = 14.0;
        world.crashApproachDirX = -1.0;
        world.crashApproachDirZ = 0.0;
        world.addCollisionBox(0.0, 0.0, -1.0, 1.0, 2.0, 1.0);
        SoftNode node = addNode(world, -0.02, 1.0, 0.0, 1.0);
        node.group0 = "front";
        node.radius = 0.04;
        for (int tick = 0; tick < 8; tick++) {
            node.position.x = -0.02;
            node.velocity.x = -14.0;
            world.step(0.05, 10);
        }
        double plastic = Math.sqrt(node.plasticX * node.plasticX
                + node.plasticY * node.plasticY + node.plasticZ * node.plasticZ);
        check(plastic < 1.0e-9, "normal wall contact must stay elastic, got " + plastic);
    }

    private static void testStepSideIsWallTopIsGround() {
        // There is no block or height whitelist any more.  A horizontal face
        // is a wall even when it is only one block high; a top face is ground
        // and never a wall.  The side of a half slab / one-block step is a
        // legitimate contact, while driving on the top stays ground.
        SoftBodyWorld side = new SoftBodyWorld();
        side.gravityScale = 0.0;
        side.groundY = 0.0;
        side.damageUpdateEnabled = true;
        side.crashGateArmed = true;
        side.crashApproachSpeed = 3.0;
        side.crashApproachDirX = -1.0;
        side.addCollisionBox(0.0, 0.0, -0.5, 1.0, 1.0, 0.5);
        SoftNode sideNode = addNode(side, -0.02, 0.6, 0.0, 1.0);
        sideNode.group0 = "front";
        sideNode.radius = 0.04;
        sideNode.velocity.x = 3.0;
        side.step(0.05, 10);
        check(side.lastStepFrontWallContacts > 0,
                "a one-block side face must still be a wall");

        SoftBodyWorld top = new SoftBodyWorld();
        top.gravityScale = 0.0;
        top.groundY = 0.0;
        top.damageUpdateEnabled = true;
        top.crashGateArmed = true;
        top.crashApproachSpeed = 3.0;
        top.crashApproachDirX = -1.0;
        top.addCollisionBox(0.0, 0.0, -0.5, 1.0, 1.0, 0.5);
        SoftNode topNode = addNode(top, 0.5, 1.02, 0.0, 1.0);
        topNode.group0 = "front";
        topNode.radius = 0.04;
        topNode.velocity.y = -3.0;
        top.step(0.05, 10);
        check(top.lastStepFrontWallContacts == 0,
                "a top face must stay ground even at one block height");
    }

    private static void testWheelRoleSurvivesPartRenames() {
        // Third-party tire packs may use different part labels.  The structural
        // group remains the contract, and a spare must never become a road
        // wheel even if an old pack labels it "tire_spare" in the wheel group.
        SoftNode roadTire = new SoftNode(0);
        roadTire.part = "tyre_offroad_37";
        roadTire.group0 = "tire";
        check(roadTire.roadWheel(), "group tire must remain a road wheel");

        SoftNode relabelledTire = new SoftNode(1);
        relabelledTire.part = "tire_custom";
        relabelledTire.group0 = "body";
        check(relabelledTire.roadWheel(),
                "legacy tire-prefixed part must remain a road wheel");

        SoftNode spare = new SoftNode(2);
        spare.part = "tire_spare";
        spare.group0 = "wheel";
        check(!spare.roadWheel(),
                "spare must never become a road wheel, even in wheel group");

        SoftNode bedSpare = new SoftNode(3);
        bedSpare.part = "spare_tire";
        bedSpare.group0 = "bed";
        check(!bedSpare.roadWheel(), "bed spare must not become a road wheel");
    }

    private static void testTriangleBreaksWithBeam() {
        SoftBodyWorld world = new SoftBodyWorld();
        SoftNode a = addNode(world, 0.0, 1.0, 0.0, 5.8);
        SoftNode b = addNode(world, 1.0, 1.0, 0.0, 5.8);
        SoftNode c = addNode(world, 0.0, 2.0, 0.0, 1.0);
        SoftBeam beam = new SoftBeam(0, 1, 1.0, 1.0, 0.2, 0.85);
        beam.forceDamage = false;
        world.beams.add(beam);
        world.damage.register(world.beams);
        SoftTriangle triangle = new SoftTriangle(0, 1, 2);
        world.triangles.add(triangle);
        world.damage.registerTriangles(world.triangles, world.nodeArray());
        b.position.x = 2.0;
        world.damage.update(world.nodeArray());
        check(beam.broken, "test beam must break");
        check(triangle.broken, "adjacent triangle must break with the beam");
        check(!triangle.collision, "broken triangle collision must be disabled");
    }

    private static void testResetClearsIsolation() {
        SoftBodyWorld world = new SoftBodyWorld();
        world.groundY = -100.0;
        for (int i = 0; i < 4; i++) {
            addNode(world, i, 1.0, 0.0, 1.0);
        }
        for (int i = 0; i < 4; i++) {
            world.nodes.get(i).position.set(Double.NaN, Double.NaN, Double.NaN);
        }
        world.step(0.05, 20);
        check(world.isolated, "four poisoned nodes must isolate the world");
        check(!world.hasNaN(), "recoverNode must restore finite positions");

        world.reset();
        check(!world.isolated, "reset/repair must clear the isolation latch");
        check(world.nanEvents == 0, "reset/repair must clear the NaN event count");

        SoftNode probe = world.nodes.get(0);
        double before = probe.position.x;
        probe.velocity.x = 1.0;
        world.step(0.05, 20);
        check(probe.position.x > before + 0.01,
                "a repaired world must simulate again, moved=" + (probe.position.x - before));
    }

    private static void testDeterminism() {
        SoftBodyWorld left = new SoftBodyWorld();
        SoftBodyWorld right = new SoftBodyWorld();
        for (int i = 0; i < 6; i++) {
            double x = i % 3;
            double y = i / 3;
            left.nodes.add(node(0, 0));
            right.nodes.add(node(0, 0));
            left.nodes.get(i).position.set(x, 1.0 + y, 0.0);
            right.nodes.get(i).position.set(x, 1.0 + y, 0.0);
            left.nodes.get(i).previous.set(left.nodes.get(i).position);
            right.nodes.get(i).previous.set(right.nodes.get(i).position);
        }
        for (int i = 0; i < 6; i++) {
            for (int j = i + 1; j < 6; j++) {
                SoftBeam bl = new SoftBeam(i, j, 1.0, 1.0, 0.2, 0.85);
                SoftBeam br = new SoftBeam(i, j, 1.0, 1.0, 0.2, 0.85);
                bl.forceDamage = false;
                br.forceDamage = false;
                left.beams.add(bl);
                right.beams.add(br);
            }
        }
        left.damage.register(left.beams);
        right.damage.register(right.beams);
        for (int tick = 0; tick < 10; tick++) {
            left.step(0.05, 20);
            right.step(0.05, 20);
        }
        for (int i = 0; i < 6; i++) {
            check(Math.abs(left.nodes.get(i).position.x - right.nodes.get(i).position.x) < 1.0e-12,
                    "deterministic x");
            check(Math.abs(left.nodes.get(i).position.y - right.nodes.get(i).position.y) < 1.0e-12,
                    "deterministic y");
        }
    }

    private static SoftNode addNode(SoftBodyWorld world, double x, double y, double z, double mass) {
        SoftNode node = node(world.nodes.size(), mass);
        node.position.set(x, y, z);
        node.previous.set(node.position);
        node.rest.set(node.position);
        world.addNode(node);
        return node;
    }

    private static SoftNode node(int index, double mass) {
        SoftNode node = new SoftNode(index);
        node.setMass(mass);
        return node;
    }

    private static void check(boolean condition, String message) {
        if (!condition) {
            throw new AssertionError(message);
        }
    }
}
