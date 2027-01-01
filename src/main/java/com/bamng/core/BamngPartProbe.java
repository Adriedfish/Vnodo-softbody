package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;
import java.util.Map;

/**
 * Structural probe for the part graph.  It answers one question the crash
 * regression cannot: when the bumper is driven backwards, does the force
 * actually travel through the joints into the engine and then into the cab,
 * or is the shell still a single welded blob?
 */
public final class BamngPartProbe {
    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        PartAssembly assembly = world.parts;
        SoftNode[] array = world.nodes.toArray(new SoftNode[0]);

        StringBuilder parts = new StringBuilder();
        for (Map.Entry<String, PartAssembly.Part> entry : assembly.parts().entrySet()) {
            PartAssembly.Part part = entry.getValue();
            if (part.nodes.isEmpty()) {
                continue;
            }
            if (parts.length() > 0) {
                parts.append(' ');
            }
            parts.append(entry.getKey()).append('=').append(part.nodes.size());
        }
        System.out.println("PARTS " + parts);

        StringBuilder joints = new StringBuilder();
        int welds = 0;
        int hinges = 0;
        int sliders = 0;
        for (PartAssembly.Joint joint : assembly.joints()) {
            switch (joint.type) {
                case WELD -> welds++;
                case HINGE -> hinges++;
                case SLIDER -> sliders++;
            }
            if (joints.length() > 0) {
                joints.append(' ');
            }
            joints.append(joint.a.name).append('-').append(joint.b.name)
                    .append(':').append(joint.type.name().charAt(0))
                    .append(':').append(String.format(Locale.ROOT, "%.2f", joint.rests[0]))
                    .append('/').append(joint.nodesA.length);
        }
        System.out.println("JOINTS weld=" + welds + " hinge=" + hinges + " slider=" + sliders);
        System.out.println("JOINTMAP " + joints);

        // Measure where the blocks sit before the hit.
        assembly.part("bumper_front").refresh(array);
        assembly.part("engine_bay_front").refresh(array);
        assembly.part("cabin_floor").refresh(array);
        assembly.part("chassis").refresh(array);
        double engineX0 = assembly.part("engine_bay_front").cx;
        double cabX0 = assembly.part("cabin_floor").cx;
        double chassisX0 = assembly.part("chassis").cx;
        double bumperX0 = assembly.part("bumper_front").cx;

        // One tick of a hard nose impact, substep by substep: 40 substeps of
        // 4 cm each is 1.6 blocks in 50 ms.  The wall pins the bumper after
        // every correction, exactly like a block would.  Teleporting the
        // bumper 1.2 blocks in one go made the closest pairs pass through each
        // other, which is why the single-tick version reported zero.
        double[] bumperStart = new double[assembly.part("bumper_front").nodes.size()];
        for (int i = 0; i < bumperStart.length; i++) {
            bumperStart[i] = array[assembly.part("bumper_front").nodes.get(i)].position.x;
        }
        // Every part's centre before the hit, so the printed table shows the
        // whole load path bumper -> engine -> firewall -> cab -> frame instead
        // of the four centres the old version sampled.
        Map<String, double[]> before = new java.util.LinkedHashMap<>();
        for (Map.Entry<String, PartAssembly.Part> entry : assembly.parts().entrySet()) {
            PartAssembly.Part part = entry.getValue();
            if (part.nodes.isEmpty()) {
                continue;
            }
            part.refresh(array);
            before.put(entry.getKey(), new double[] {part.cx, part.cy, part.cz});
        }
        int[] bumperNodes = new int[bumperStart.length];
        for (int i = 0; i < bumperNodes.length; i++) {
            bumperNodes[i] = assembly.part("bumper_front").nodes.get(i);
        }
        // 0.8 blocks is enough for the nose to reach the engine bay without
        // passing through it.  At 1.6 the pinned bumper teleports past the
        // engine and the push direction flips halfway, which cancelled out and
        // read as "engine did not move".
        // The ramp has to START at zero.  Seeding it with the final value made
        // every one of the forty substeps a full 0.8 m step, so the "4 cm per
        // substep" the comment promised never happened and the probe measured a
        // teleport, not a crush.
        //
        // Step size is a knob because the answer depends on it: the part-pair
        // contact may only separate 8 mm per call, so a 20 mm substep buries the
        // bumper deeper than the solver can dig it out, and the overlap axis
        // flips.  Run -Dvnodo.probe.step=0.002 to see the same hit integrated
        // finely.
        double step = Double.parseDouble(System.getProperty("vnodo.probe.step", "0.02"));
        double total = Double.parseDouble(System.getProperty("vnodo.probe.total", "0.8"));
        int steps = Math.max(1, (int) Math.round(total / step));
        double push = 0.0;
        for (int s = 0; s < steps; s++) {
            push = Math.min(total, push + step);
            for (int i = 0; i < bumperNodes.length; i++) {
                array[bumperNodes[i]].position.x = bumperStart[i] - push;
            }
            assembly.solve(array, 0.00125);
            for (int i = 0; i < bumperNodes.length; i++) {
                if (array[bumperNodes[i]].position.x > bumperStart[i] - push) {
                    array[bumperNodes[i]].position.x = bumperStart[i] - push;
                }
            }
        }

        assembly.part("bumper_front").refresh(array);
        assembly.part("engine_bay_front").refresh(array);
        assembly.part("cabin_floor").refresh(array);
        assembly.part("chassis").refresh(array);

        double engineShift = engineX0 - assembly.part("engine_bay_front").cx;
        double cabShift = cabX0 - assembly.part("cabin_floor").cx;
        double chassisShift = chassisX0 - assembly.part("chassis").cx;
        double bumperShift = bumperX0 - assembly.part("bumper_front").cx;

        PartAssembly.Part bumperPart = assembly.part("bumper_front");
        PartAssembly.Part enginePart = assembly.part("engine_bay_front");
        System.out.println("AABB bumper=[" + fmt(bumperPart.minX) + "," + fmt(bumperPart.maxX)
                + "]x[" + fmt(bumperPart.minY) + "," + fmt(bumperPart.maxY)
                + "]y[" + fmt(bumperPart.minZ) + "," + fmt(bumperPart.maxZ) + "]z");
        System.out.println("AABB engine=[" + fmt(enginePart.minX) + "," + fmt(enginePart.maxX)
                + "]x[" + fmt(enginePart.minY) + "," + fmt(enginePart.maxY)
                + "]y[" + fmt(enginePart.minZ) + "," + fmt(enginePart.maxZ) + "]z");

        System.out.println("CRUSH push=" + fmt(push)
                + " bumper=" + fmt(bumperShift)
                + " engine=" + fmt(engineShift)
                + " cab=" + fmt(cabShift)
                + " chassis=" + fmt(chassisShift)
                + " maxJointForce=" + fmt(assembly.lastMaxJointForce)
                + " broken=" + assembly.brokenJoints
                + " contacts=" + assembly.contactEvents);

        StringBuilder loads = new StringBuilder();
        for (PartAssembly.Joint joint : assembly.joints()) {
            if (joint.lastForce < 1.0) {
                continue;
            }
            if (loads.length() > 0) {
                loads.append(' ');
            }
            loads.append(joint.a.name).append('-').append(joint.b.name)
                    .append('=').append(fmt(joint.lastForce))
                    .append(joint.broken ? "!" : "");
        }
        System.out.println("LOADS " + loads);

        // Whole-body displacement in millimetres.  A part that never moves is a
        // part the load never reached, and one decimal place of a block hid
        // that: the old line printed cab=0.0 for anything under 5 cm.
        StringBuilder table = new StringBuilder();
        for (Map.Entry<String, PartAssembly.Part> entry : assembly.parts().entrySet()) {
            PartAssembly.Part part = entry.getValue();
            double[] start = before.get(entry.getKey());
            if (start == null || part.nodes.isEmpty()) {
                continue;
            }
            part.refresh(array);
            if (table.length() > 0) {
                table.append(' ');
            }
            table.append(entry.getKey()).append('=')
                    .append(mm(part.cx - start[0])).append(',')
                    .append(mm(part.cy - start[1])).append(',')
                    .append(mm(part.cz - start[2]));
        }
        System.out.println("SHIFT_MM " + table);
    }

    /** Signed millimetres, so a 4 mm cab shove is not reported as zero. */
    private static String mm(double blocks) {
        return String.format(Locale.ROOT, "%+.1f", blocks * 1000.0);
    }

    private static String fmt(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }
}
