package com.bamng.core.v2;

import com.bamng.core.PartAssembly;
import com.bamng.core.SoftBeam;
import com.bamng.core.SoftBodyWorld;
import com.bamng.core.SoftNode;
import com.bamng.core.VehicleBody;

import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

/** Turns a built Vettura body into the flat-array lattice, keeping the material. */
public final class FromVettura {
    public final BeamArray body;
    public final Set<Integer> frontNodes = new HashSet<>();
    public final Map<Integer, String> partOf = new HashMap<>();
    public final double mass;
    public final double frontX;
    public final double rearX;
    public final double topY;

    private FromVettura(BeamArray body, VehicleBody vehicle) {
        this.body = body;
        SoftBodyWorld world = vehicle.world;        double m = 0.0;
        double front = -1.0e9;
        double rear = 1.0e9;
        double top = -1.0e9;
        for (SoftNode node : world.nodes) {
            m += node.mass;
        }
        this.mass = m;

        if (world.parts != null) {
            for (Map.Entry<String, PartAssembly.Part> e : world.parts.parts().entrySet()) {
                for (int index : e.getValue().nodes) {
                    this.partOf.put(index, e.getKey());
                    if (e.getKey().startsWith("bumper") || e.getKey().startsWith("engine_bay")) {
                        this.frontNodes.add(index);
                    }
                }
            }
        }
        for (SoftNode node : world.nodes) {
            front = Math.max(front, node.position.x);
            rear = Math.min(rear, node.position.x);
            top = Math.max(top, node.position.y);
        }
        this.frontX = front;
        this.rearX = rear;
        this.topY = top;

        // Mark tyre nodes: they meet the ground by rolling, the body does not.
        for (Map.Entry<Integer, String> e : this.partOf.entrySet()) {
            if (e.getValue() != null && e.getValue().startsWith("wheel")
                    && e.getKey() < body.nodeCount) {
                body.tyre[e.getKey()] = true;
            }
        }
    }

    /**
     * Copy positions, masses, anchors and every beam's material numbers.  The
     * material is the shipped one -- beamSpring, beamDamp, beamDeform,
     * beamStrength, deformLimit -- so a difference in the results comes from the
     * solver, not from different steel.
     */
    public static FromVettura convert(VehicleBody vehicle, double anchorK) {
        SoftBodyWorld world = vehicle.world;
        int n = world.nodes.size();
        int b = world.beams.size();
        BeamArray out = new BeamArray(n + 1, b + 1);
        Map<Integer, Integer> index = new HashMap<>();
        for (int i = 0; i < n; i++) {
            SoftNode node = world.nodes.get(i);
            int id = out.addNode(node.position.x, node.position.y, node.position.z,
                    Math.max(0.05, node.mass));
            index.put(i, id);
            out.tx[id] = node.targetX;
            out.ty[id] = node.targetY;
            out.tz[id] = node.targetZ;
            if (node.anchored) {
                // Acceleration produced by one metre of anchor error:
                // stiffness / node mass.  Passing the raw stiffness as if it
                // were an acceleration made the mount mass-dependent, and it
                // yanked the shell hard enough to yield beams while parked.
                out.anchorK[id] = node.anchorStiffness / Math.max(0.05, node.mass);
            }
            out.plasticLimit[id] = node.plasticLimit;
        }
        for (SoftBeam beam : world.beams) {
            Integer ia = index.get(beam.a);
            Integer ib = index.get(beam.b);
            if (ia == null || ib == null) {
                continue;
            }
            int id = out.addBeam(ia, ib,
                    Math.max(1.0e3, beam.beamSpring),
                    Math.max(1.0, beam.beamDamp),
                    Math.max(1.0, beam.beamDeform),
                    Math.max(1.0e3, beam.beamStrength),
                    beam.deformLimit);
            // Take the authored rest length, not one recomputed from the spawn
            // positions.  The shipped beams carry precompression and a rest
            // length that is not the distance between the nodes at spawn; using
            // the distance made every such beam look pre-compressed by up to a
            // metre, which is why 1468 beams "yielded" with the truck parked.
            out.restLength[id] = beam.restLength;
            out.originalLength[id] = beam.originalRestLength;
            out.yieldPos[id] = Math.max(1.0, beam.beamDeform);
            out.yieldNeg[id] = -Math.max(1.0, beam.beamDeform);
        }
        out.refreshValence();
        FromVettura result = new FromVettura(out, vehicle);
        return result;
    }
}
