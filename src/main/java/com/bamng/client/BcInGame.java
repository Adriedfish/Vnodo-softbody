package com.bamng.client;

import com.antaurora.vettura.vehicle.PickupTruckEntity;
import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.bamng.core.BcKernel;
import com.bamng.core.BcVehicle;
import com.bamng.core.VetturaBridge;
import com.bamng.core.VoxelSnapshot;
import net.minecraft.core.BlockPos;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.phys.AABB;
import net.minecraft.world.phys.shapes.VoxelShape;

import com.antaurora.vettura.vehicle.physics.Drivetrain;
import com.antaurora.vettura.vehicle.physics.VehicleInput;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import java.util.ArrayList;
import java.util.List;

/**
 * In-game physics for Vnodo-controlled vehicles:
 * a self-supporting Beamcraft-style vehicle (stiff truss + 4 pressure wheels)
 * stepped on the 2000 Hz kernel, with the Vettura entity pose written back
 * through VetturaBridge.writeBackSoft.
 */
public final class BcInGame {


    public final BcKernel kernel;
    public final BcVehicle vehicle;
    final VoxelSnapshot snapshot = new VoxelSnapshot();
    private double steerNow;

    private BcInGame(BcKernel kernel, BcVehicle vehicle) {
        this.kernel = kernel;
        this.vehicle = vehicle;
        this.vehicle.computePose();
    }

    public static BcInGame create(PickupTruckEntity truck,
                                  com.antaurora.vettura.vehicle.physics.VehicleSpec spec) {
        BcKernel k = com.bamng.core.BcVehicleFactory.build(spec);
        // BcVehicle picks its front/rear/top/bottom node sets from the world
        // extremes at construction time.  Build it BEFORE the rotation into the
        // spawned orientation: after the rotation the x-extremes are the sides
        // and the pose frame came out rotated by a wrong angle (bc yaw 0.501 rad
        // for a truck at 59.5 deg), the write-back then threw the entity over
        // and the shell followed it (lag 0.145, maxV 17 at T2, beams broken).
        BcVehicle vehicle = new BcVehicle(k);
        org.joml.Quaternionf orient = truck.orientation(1.0F, new org.joml.Quaternionf());
        placeVehicle(vehicle, orient, truck.getX(), truck.getY(), truck.getZ(),
                spec.comX, spec.comY, spec.comZ);
        vehicle.computePose();
        return new BcInGame(k, vehicle);
    }

    public static void placeVehicle(BcVehicle v, org.joml.Quaternionfc q,
                                    double x,double y,double z,double cx,double cy,double cz) {
        int bx=(int)Math.rint(x), by=(int)Math.rint(y), bz=(int)Math.rint(z);
        v.spawnOrigin(bx,by,bz);
        placeTruss(v.kernel,q,x-bx,y-by,z-bz,cx,cy,cz);
    }

    /**
     * Rotate the axis-aligned truss into the truck's full orientation
     * (yaw + pitch + roll) and move its COM onto Vettura's COM offset.
     *
     * <p>It used to rotate by the entity yaw only: a truck spawned on a slope
     * got a level truss, writeBackSoft then wrote that level pose back as the
     * entity orientation and the truck was snapped flat on the first tick.
     * Vettura's model frame is X = right, Y = up, Z = backward; the truss is
     * x = forward, y = up, z = right, so its world basis is
     * right = q*X, up = q*Y, forward = q*(-Z).  With a pure yaw quaternion this
     * reduces exactly to the old fx/fz, rx/rz formula.</p>
     */
    public static void placeTruss(BcKernel k, org.joml.Quaternionfc orient,
                                  double ox, double oy, double oz,
                                  double specComX, double specComY, double specComZ) {
        org.joml.Vector3f right = orient.transform(new org.joml.Vector3f(1.0f, 0.0f, 0.0f));
        org.joml.Vector3f up = orient.transform(new org.joml.Vector3f(0.0f, 1.0f, 0.0f));
        org.joml.Vector3f fwd = orient.transform(new org.joml.Vector3f(0.0f, 0.0f, -1.0f));
        double fx = fwd.x, fy = fwd.y, fz = fwd.z;
        double ux = up.x, uy = up.y, uz = up.z;
        double rx = right.x, ry = right.y, rz = right.z;
        double comX = 0.0, comY = 0.0, comZ = 0.0, m = 0.0;
        for (int i = 0; i < k.n; i++) {
            double lx = k.px[i], ly = k.py[i], lz = k.pz[i];
            k.px[i] = (float) (lx * fx + ly * ux + lz * rx);
            k.py[i] = (float) (lx * fy + ly * uy + lz * ry);
            k.pz[i] = (float) (lx * fz + ly * uz + lz * rz);
            comX += k.mass[i] * k.px[i];
            comY += k.mass[i] * k.py[i];
            comZ += k.mass[i] * k.pz[i];
            m += k.mass[i];
        }
        comX /= m;
        comY /= m;
        comZ /= m;
        org.joml.Vector3f comOff = orient.transform(new org.joml.Vector3f(
                (float) specComX, (float) specComY, (float) specComZ));
        double dx = ox + comOff.x - comX;
        double dz = oz + comOff.z - comZ;
        // Vertical: put the LOWEST node on the truck origin (the ground level),
        // not the COM on spec.comY.  The truss COM is ~0.739 m above its wheel
        // bottoms while Vettura's comY is 0.72, so COM alignment started the
        // wheels ~2 cm inside the ground; BcKernel cannot push a node out
        // again, the tyre contact then had all three hit axes true and the
        // truck would not drive (measured: vF stays ~0 with 3 kN drive).
        double minY = Double.MAX_VALUE;
        for (int i = 0; i < k.n; i++) {
            if (k.py[i] < minY) minY = k.py[i];
        }
        double dy = oy - minY;
        for (int i = 0; i < k.n; i++) {
            k.px[i] += (float) dx;
            k.py[i] += (float) dy;
            k.pz[i] += (float) dz;
        }
    }
    public void step(PickupTruckEntity truck, VehiclePhysics physics, double driveForce,
                     float brake, float steerRight, com.bamng.core.BcShell shell,
                     org.joml.Quaternionf spawn, org.joml.Quaternionf previous) {
        // 1) block snapshot around the vehicle
        int cx = (int) Math.floor(this.vehicle.comX);
        int cy = (int) Math.floor(this.vehicle.comY);
        int cz = (int) Math.floor(this.vehicle.comZ);
        Level level = truck.level();
        // same shared snapshot as the shell (9x7x9 blocks instead of 13x8x13)
        fillSnapshot(level, this.snapshot, cx, cy, cz);
        int endX=(int)Math.floor(vehicle.comX+vehicle.vx*0.05);
        int endY=(int)Math.floor(vehicle.comY+vehicle.vy*0.05);
        int endZ=(int)Math.floor(vehicle.comZ+vehicle.vz*0.05);
        if(endX!=cx || endY!=cy || endZ!=cz)
            extendSnapshot(level,snapshot,endX,endY,endZ);

        this.steerNow = steer(this.vehicle, physics.spec, steerNow, steerRight);
        physics.steer = steerNow;

        kernel.roadHits=0;
        shell.simulation.tick(vehicle,physics,snapshot,driveForce,brake,
                truck.getX(),truck.getY(),truck.getZ(),spawn,previous);
        writeWheels(vehicle,physics,snapshot);
    }

    /** Keyboard steering follows the same speed-dependent lock as the vehicle spec. */
    public static double steer(BcVehicle v, com.antaurora.vettura.vehicle.physics.VehicleSpec spec,
                               double current, double input) {
        // Use the loaded tyre grip under power. During a slide the forward
        // projection drops even as the truck keeps moving sideways. Using
        // that projection alone would feed in still more lock.
        var tire = v.kernel.wheels[0];
        double speed = Math.hypot(v.vx, v.vz);
        double grip=tire.fullLoad*tire.slidingBase*tire.treadCoef;
        if (input!=0 && speed>1) {
            // A spinning driven axle has less lateral grip available.
            double rear=spec.radius*Math.max(Math.abs(wheelOmega(v.kernel,2)),Math.abs(wheelOmega(v.kernel,3)));
            // Reserve part of the friction circle for propulsion. The unloaded
            // inside wheel can spin even when the axle average still looks normal.
            double slip=Math.max(0,(rear-speed)/speed);
            grip*=0.84/Math.sqrt(1+9*slip*slip);
        }
        double target = input * spec.steerLimit(speed, grip);
        double rate = (input == 0 ? spec.steerReturn : spec.steerRate) * 0.05;
        double change = Math.max(-rate, Math.min(rate, target - current));
        if (Math.abs(change) < 1e-5) return current;
        for (int w=0; w<2; w++) rotateWheel(v.kernel, v, w, -change);
        return current + change;
    }

    /** Vettura orders the left wheel first. The truss builder creates the
     * positive lateral (right) wheel first on each axle. Travel is measured
     * from the authored hub in the vehicle up direction, not world Y. */
    public static void writeWheels(BcVehicle v, VehiclePhysics physics, VoxelSnapshot snap) {
        for (int w = 0; w < 4 && w < physics.spinRate.length; w++) {
            int truss=(w & ~1) + (physics.spec.hubX[w]<0 ? 1 : 0);
            int ring=12+34*truss, hub=ring+32;
            double x=(v.worldX(hub)+v.worldX(hub+1))*0.5-v.comX;
            double y=(v.worldY(hub)+v.worldY(hub+1))*0.5-v.comY;
            double z=(v.worldZ(hub)+v.worldZ(hub+1))*0.5-v.comZ;
            double travel=x*v.upX+y*v.upY+z*v.upZ+physics.spec.comY-physics.spec.hubY;
            physics.travel[w]=travel;
            physics.wheelSteer[w]=physics.spec.steered[w] ? physics.steer : 0;
            boolean supported=false;
            if(snap!=null) for(int i=ring;i<hub;i++) {
                if(snap.isSolid(v.worldX(i),v.worldY(i)-0.004,v.worldZ(i))) {
                    supported=true;
                    break;
                }
            }
            physics.contact[w]=supported;
            double omega = -wheelOmega(v.kernel,truss);
            physics.spinRate[w] = (float) omega;
            physics.spin[w] = (float) ((physics.spin[w] + omega * 0.05) % (Math.PI * 2.0));
        }
    }

    /**
     * Angular speed (rad/s) of wheel w around its own hub axis.  The truss is
     * rotated into the truck's spawn yaw, so the hub axis is no longer world z;
     * take it from the two hub nodes (cR - cL).  The old world-z assumption
     * only worked for a truck spawned at yaw 0.
     */
    public static double wheelOmega(BcKernel k, int wheel) {
        return com.bamng.core.BcDrive.wheelOmega(k,wheel);
    }

    /** The native gearbox has a hold mode which still permits anti-stall
     * and redline shifts. Keep the new gear through clutch re-engagement. */
    public static void holdUpshift(com.antaurora.vettura.vehicle.physics.Drivetrain dt,
                                   int before, double shiftTime) {
        if (before>0 && dt.shifting() && dt.shiftTarget>before && dt.shiftsItself() && dt.pedal>0)
            dt.manualHold=Math.max(dt.manualHold, 6*shiftTime);
    }

    // The clutch updates at 20 Hz. Average consecutive axle samples to
    // reject alternating wheel-hop feedback while retaining steady slip.
    private final AxleFilter axle = new AxleFilter();
    // Limit only rising drive torque near standstill. Never delay brake,
    // throttle release or a reversal through neutral. One tick is 50 ms.
    public static final class Launch {
        private double last;
        public double apply(double requested,double speed,double brake,boolean pulling) {
            if (pulling && brake<=0.01 && Math.abs(speed)<3.0) {
                double previous=requested*last>0 ? Math.abs(last) : 0;
                double rise=1200+300*Math.abs(speed);
                requested=Math.copySign(Math.min(Math.abs(requested),previous+rise),requested);
            }
            last=requested;
            return requested;
        }
    }
    final Launch launch=new Launch();
    public double axleSpeed() { return axle.sample(kernel); }

    // Keep Vettura's actual shift, clutch, engine and gear ratios. At full
    // load the soft tyres can reach equilibrium below its redline shift.
    // Request the next ratio only when its projected RPM can carry load.
    public static final class ShiftAssist {
        private double previous=Double.NaN;
        private double acceleration;

        public VehicleInput shiftInput(Drivetrain dt, VehicleSpec spec, VehicleInput input,
                                          double speed, double omega) {
            if (!Double.isFinite(speed)) { previous=Double.NaN; acceleration=0; return input; }
            if (Double.isFinite(previous)) acceleration+=0.10*((speed-previous)/0.05-acceleration);
            previous=speed;
            int g=dt.gear;
            // In a loaded high gear, let falling road speed or low engine rpm
            // release the hold. Do not inhibit kickdown when struggling uphill.
            if (g>=4 && dt.running && dt.shiftsItself() && !dt.shifting() && input.driver()
                    && input.shift()==0 && !input.transfer() && !input.handbrake()
                    && input.throttle()>=0.8 && input.brake()==0 && speed>0
                    && Math.abs(omega*spec.radius-speed)<0.15*speed && acceleration>-0.30
                    && dt.rpm()>Math.max(1.7*spec.idleRpm,0.40*spec.cutRpm))
                dt.manualHold=Math.max(0.10,dt.manualHold);
            if (!dt.running || !dt.shiftsItself() || dt.shifting() || dt.manualHold>0.10
                    || acceleration < -0.30 || !Double.isFinite(omega)
                    || g<3 || g>=spec.gears.length || input.shift()!=0 || input.transfer()
                    || input.throttle()<0.8 || input.brake()>0 || input.handbrake() || !input.driver()
                    || speed<=0 || Math.abs(omega*spec.radius-speed)>0.15*speed) return input;
            double rpm=Math.min(dt.rpm(),Math.abs(omega*dt.ratio())*30/Math.PI);
            double next=rpm*spec.gears[g]/spec.gears[g-1];
            if (rpm < spec.cutRpm*(g==3 ? 0.68 : 0.55)
                    || next<Math.max(1.8*spec.idleRpm,0.43*spec.cutRpm)) return input;
            return new VehicleInput(input.throttle(),input.brake(),input.steer(),input.handbrake(),
                    1,input.transfer(),input.ignition(),input.fuel(),input.driver());
        }
    }
    public final ShiftAssist assist=new ShiftAssist();

    public static final class AxleFilter {
      private double lastAxle = Double.NaN;
      public double sample(BcKernel kernel) {
        double raw = -0.5*(wheelOmega(kernel,2)+wheelOmega(kernel,3));
        double value = Double.isFinite(lastAxle) ? (lastAxle+raw)*0.5 : raw;
        lastAxle=raw;
        return value;
      }
    }

    /** Refresh torque directions as the material points rotate. No extra integration steps. */
    public static void advance(BcKernel k, VoxelSnapshot snap, double drive, double brake) {
        com.bamng.core.BcDrive.advance(k,snap,drive,brake);
    }

    /**
     * Apply a tangential force to the 32 ring nodes of one wheel, around the
     * wheel's own hub axis (cR - cL).  At yaw 0 the axis is +z and this reduces
     * exactly to the old (dy, -dx)/len formula; at any other spawn yaw the old
     * formula pushed the ring partly sideways/vertically and the truck could
     * not drive off.
     */
    public static void tangential(BcKernel k, int wheel, double force) {
        com.bamng.core.BcDrive.tangential(k,wheel,force);
    }

    /**
     * Steer one wheel around the truss's own up axis (not world y): once the
     * truss is created with the truck's full orientation (pitch/roll on a
     * slope), rotating the knuckle around world y steered the wheel out of its
     * plane and left a sideways scrub force.  At zero pitch/roll the Rodrigues
     * formula reduces exactly to the old 2D yaw rotation.
     */
    public static void rotateWheel(BcKernel kernel, BcVehicle vehicle, int wheel, double angle) {
        kernel.wheels[wheel].steerBy(kernel, angle);
        int base = 12 + wheel * 34;
        int cL = base + 32, cR = base + 33;
        double cx = 0.5 * (kernel.px[cL] + kernel.px[cR]);
        double cy = 0.5 * (kernel.py[cL] + kernel.py[cR]);
        double cz = 0.5 * (kernel.pz[cL] + kernel.pz[cR]);
        double ux = vehicle.upX, uy = vehicle.upY, uz = vehicle.upZ;
        double c = Math.cos(angle), s = Math.sin(angle);
        double vx = 0.5 * (kernel.vx[cL] + kernel.vx[cR]);
        double vy = 0.5 * (kernel.vy[cL] + kernel.vy[cR]);
        double vz = 0.5 * (kernel.vz[cL] + kernel.vz[cR]);
        for (int i = 0; i < 34; i++) {
            int nid = base + i;
            double dx = kernel.px[nid] - cx;
            double dy = kernel.py[nid] - cy;
            double dz = kernel.pz[nid] - cz;
            double dot = ux * dx + uy * dy + uz * dz;
            double crx = uy * dz - uz * dy;
            double cry = uz * dx - ux * dz;
            double crz = ux * dy - uy * dx;
            kernel.px[nid] = (float) (cx + dx * c + crx * s + ux * dot * (1.0 - c));
            kernel.py[nid] = (float) (cy + dy * c + cry * s + uy * dot * (1.0 - c));
            kernel.pz[nid] = (float) (cz + dz * c + crz * s + uz * dot * (1.0 - c));
            dx = kernel.vx[nid] - vx;
            dy = kernel.vy[nid] - vy;
            dz = kernel.vz[nid] - vz;
            dot = ux * dx + uy * dy + uz * dz;
            kernel.vx[nid] = (float) (vx + dx*c + (uy*dz-uz*dy)*s + ux*dot*(1-c));
            kernel.vy[nid] = (float) (vy + dy*c + (uz*dx-ux*dz)*s + uy*dot*(1-c));
            kernel.vz[nid] = (float) (vz + dz*c + (ux*dy-uy*dx)*s + uz*dot*(1-c));
        }
    }

    /** Fill a block snapshot around (cx, cy, cz): empty / full / collision-box list. Shared by BcInGame and BcShellRuntime. */
    public static void fillSnapshot(Level level, VoxelSnapshot snap, int cx, int cy, int cz) {
        snap.clear();
        extendSnapshot(level, snap, cx, cy, cz);
    }

    static void extendSnapshot(Level level, VoxelSnapshot snap, int cx, int cy, int cz) {
        var cursor=new BlockPos.MutableBlockPos();
        snap.build(cx - 4, cy - 3, cz - 4, cx + 4, cy + 3, cz + 4,
                (x, y, z, boxes) -> blockAt(level, snap, cursor.set(x,y,z), x, y, z, boxes));
    }

    private static int blockAt(Level level, VoxelSnapshot snap, BlockPos pos, int x, int y, int z, ArrayList<float[]> out) {
        BlockState state = level.getBlockState(pos);
        if (state.isAir()) return VoxelSnapshot.EMPTY;
        if (state.getBlock() instanceof com.antaurora.vettura.road.RoadShapeBlock
                && level.getBlockEntity(pos) instanceof com.antaurora.vettura.road.RoadShapeBlockEntity road) {
            var layers = road.layers();
            var shapes = new com.antaurora.vettura.road.RoadShape[layers.size()];
            for (int i=0; i<shapes.length; i++) shapes[i]=layers.get(i).shape();
            return snap.cacheRoad(x,y,z,shapes,road.ground()!=null && !road.ground().isAir());
        }
        VoxelShape shape = state.getCollisionShape(level, pos);
        if (shape.isEmpty()) {
            return VoxelSnapshot.EMPTY;
        }
        if(shape==net.minecraft.world.phys.shapes.Shapes.block()) return VoxelSnapshot.FULL;
        List<AABB> boxes = shape.toAabbs();
        if (boxes.size() == 1) {
            AABB b = boxes.get(0);
            if (b.minX <= 1.0e-3 && b.minY <= 1.0e-3 && b.minZ <= 1.0e-3
                    && b.maxX >= 0.999 && b.maxY >= 0.999 && b.maxZ >= 0.999) {
                return VoxelSnapshot.FULL;
            }
        }
        for (AABB b : boxes) {
            out.add(new float[]{(float) b.minX, (float) b.minY, (float) b.minZ,
                    (float) b.maxX, (float) b.maxY, (float) b.maxZ});
        }
        return VoxelSnapshot.BOXES;
    }
}

