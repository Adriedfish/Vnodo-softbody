package com.bamng.core;

import org.joml.Matrix3d;
import org.joml.Quaterniond;
import org.joml.Vector3d;

/**
 * Our own rigid chassis, 3D, structured after Vettura's VehiclePhysics design:
 * world-frame centre of mass + orientation quaternion + linear velocity + angular
 * velocity, body-frame inertia diag, 4 substeps per 20 Hz tick, a raycast
 * spring-damper suspension per wheel, and slip-based tyre forces acting at the
 * contact patch (so they also pitch/roll/yaw the body through torque).
 *
 * <p>No Vettura rigid body or code is used: this is our own implementation of
 * the same architecture.  Body axes: x forward, y up, z left.  Quaternion maps
 * body -> world.  Angular velocity w is in world coordinates.</p>
 */
public final class ShellVehicle {
    public static final double G = 9.81;
    public static final int SUBSTEPS = 4;

    // ---- geometry / inertia ------------------------------------------------
    public final double mass;
    public final double frontAxle;
    public final double rearAxle;
    public final double track;
    public final double cgHeight;
    /** Body-frame inertia diag: x roll, y yaw, z pitch (kg m^2). */
    public final double ix;
    public final double iy;
    public final double iz;

    // ---- state (3D rigid body) --------------------------------------------
    public final Vector3d com = new Vector3d();
    public final Quaterniond q = new Quaterniond();
    public final Vector3d v = new Vector3d();
    public final Vector3d w = new Vector3d();

    // ---- mirrored state for probes / renderers ------------------------------
    public double x;
    public double y;
    public double z;
    public double vx;
    public double vz;
    public double vy;
    public double yaw;
    public double yawRate;
    public double pitch;
    public double roll;
    public double rollAngle;
    public double pitchAngle;

    // ---- diagnostics --------------------------------------------------------
    public double lastAx;
    public double lastAy;
    public double lastAz;
    public boolean rollover;
    public double lastFrontUse;
    public double lastRearUse;

    // ---- inputs -------------------------------------------------------------
    public double throttle;
    public double brakeInput;
    public double steerInput;
    public double driveTorque = 1600.0;
    public double brakeTorque = 3000.0;
    public double tyreMu = 0.9;
    public double tyreStiffness = 8.0;
    public double cornerStiffness = 6.0;
    public double wheelInertia = 1.4;
    public double maxSteer = 0.5;
    /** Vehicle top speed (m/s); 0 = unlimited.  Drive torque fades out near it. */
    public double topSpeed = 0.0;
    public double frontDriveShare = 0.0;

    // ---- suspension ---------------------------------------------------------
    public double suspensionStiffness = 35_000.0;
    public double suspensionDamping = 3_000.0;
    /** Travel limits (m): compression and extension from the rest position. */
    public double suspensionBumpTravel = 0.12;
    public double suspensionDroopTravel = 0.12;
    public double suspensionBumpStiffness = 400_000.0;
    /** Flat ground height (m); used when world == null. */
    public double groundY = 0.0;
    /** World queries (ground + solids); null = flat ground at groundY. */
    public ShellWorld world;
    /** Hull sample points relative to CG, x/y/z triples (null = no hull collision). */
    public double[] hullPoints;
    private static final double[] SAMPLES = {-1.0, -0.66, -0.33, 0.33, 0.66, 1.0};

    public final Wheel[] wheels = new Wheel[4];

    /** Per-wheel state.  Wheel order: FL, FR, RL, RR (index 0..3). */
    public static final class Wheel {
        public final int index;
        /** Offset from CG: x forward, y up, z left (body frame, full droop). */
        public final double lx;
        public final double ly;
        public final double lz;
        public final boolean front;
        public final boolean driven;
        public final double radius;
        public double omega;
        public double load;
        public double slipRatio;
        public double slipAngle;
        public double fx;
        public double fy;
        public double use;
        public boolean contact;
        /** Suspension travel from full droop (m, compression positive). */
        public double compression;

        Wheel(int index, double lx, double ly, double lz, boolean front, boolean driven, double radius) {
            this.index = index;
            this.lx = lx;
            this.ly = ly;
            this.lz = lz;
            this.front = front;
            this.driven = driven;
            this.radius = radius;
        }
    }

    public ShellVehicle(double mass, double frontAxle, double rearAxle,
                        double track, double cgHeight, double wheelRadius) {
        this.mass = mass;
        this.frontAxle = frontAxle;
        this.rearAxle = rearAxle;
        this.track = track;
        this.cgHeight = cgHeight;
        double len = frontAxle + rearAxle;
        double height = 1.4;
        this.iy = mass * (len * len + track * track) / 12.0;
        this.ix = mass * (height * height + track * track) / 12.0;
        this.iz = mass * (len * len + height * height) / 12.0;
        double half = track * 0.5;
        double ly = wheelRadius - cgHeight;
        this.wheels[0] = new Wheel(0, frontAxle, ly, half, true, true, wheelRadius);
        this.wheels[1] = new Wheel(1, frontAxle, ly, -half, true, true, wheelRadius);
        this.wheels[2] = new Wheel(2, -rearAxle, ly, half, false, true, wheelRadius);
        this.wheels[3] = new Wheel(3, -rearAxle, ly, -half, false, true, wheelRadius);
        resetState();
    }

    /**
     * Build from explicit per-wheel geometry (used when mapping a vehicle spec):
     * offsets relative to the CG in body axes (x forward, y up, z left), the
     * front/driven flags and the body inertia diag.
     */
    public ShellVehicle(double mass, double cgHeight, double[] lx, double[] ly, double[] lz,
                        boolean[] front, boolean[] driven, double[] radius,
                        double ix, double iy, double iz) {
        this.mass = mass;
        this.cgHeight = cgHeight;
        this.ix = ix;
        this.iy = iy;
        this.iz = iz;
        double f = 0.0, r = 0.0;
        int fc = 0, rc = 0;
        double zmin = Double.MAX_VALUE, zmax = -Double.MAX_VALUE;
        for (int i = 0; i < 4; i++) {
            if (front[i]) {
                f += lx[i];
                fc++;
            } else {
                r -= lx[i];
                rc++;
            }
            zmin = Math.min(zmin, lz[i]);
            zmax = Math.max(zmax, lz[i]);
        }
        this.frontAxle = fc > 0 ? f / fc : 1.7;
        this.rearAxle = rc > 0 ? r / rc : 1.7;
        this.track = zmax > zmin ? zmax - zmin : 1.6;
        for (int i = 0; i < 4; i++) {
            this.wheels[i] = new Wheel(i, lx[i], ly[i], lz[i], front[i], driven[i], radius[i]);
        }
        resetState();
    }

    /**
     * Build a chassis from a Vettura VehicleSpec (same mapping the in-game
     * bridge uses): wheel offsets from hub - com, body inertia diag permuted
     * (ix_v = iz_o, iy_v = iy_o, iz_v = ix_o), suspension from the per-wheel
     * spring/damping arrays, engine torque from the torque curve.
     */
    public static ShellVehicle fromSpec(com.antaurora.vettura.vehicle.physics.VehicleSpec spec) {
        int n = Math.max(1, Math.min(4, spec.wheels));
        double[] lx = new double[4];
        double[] ly = new double[4];
        double[] lz = new double[4];
        double[] radius = new double[4];
        boolean[] front = new boolean[4];
        boolean[] driven = new boolean[4];
        double spring = 0.0;
        double damping = 0.0;
        for (int i = 0; i < 4; i++) {
            int j = Math.min(i, n - 1);
            lx[i] = -(spec.hubZ[j] - spec.comZ);
            ly[i] = spec.hubY - spec.comY;
            lz[i] = spec.hubX[j] - spec.comX;
            radius[i] = spec.radius;
            front[i] = spec.front[j];
            driven[i] = spec.driven[j];
            spring += spec.spring[j];
            damping += spec.damping[j];
        }
        ShellVehicle car = new ShellVehicle(spec.mass, spec.comY, lx, ly, lz, front, driven, radius,
                spec.iz, spec.iy, spec.ix);
        car.suspensionStiffness = spring / 4.0;
        car.suspensionDamping = damping / 4.0;
        car.suspensionBumpTravel = spec.bump;
        car.suspensionDroopTravel = spec.droop;
        car.maxSteer = spec.maxSteer;
        car.topSpeed = spec.topSpeed;
        car.tyreMu = 0.9;
        double peak = 0.0;
        if (spec.torqueNm != null) {
            for (double t : spec.torqueNm) {
                peak = Math.max(peak, t);
            }
        }
        int drivenCount = 0;
        for (int i = 0; i < 4; i++) {
            if (driven[i]) {
                drivenCount++;
            }
        }
        car.driveTorque = drivenCount > 0 ? peak * 8.0 / drivenCount : 0.0;
        car.brakeTorque = 3000.0;
        car.setVetturaHull(spec.hull, spec.comX, spec.comY, spec.comZ);
        return car;
    }

    /**
     * Copy a Vettura hull (points relative to the entity origin, Vettura body
     * axes) into our frame: ours = (-z_v, y_v, x_v), relative to the CG.
     */
    public void setVetturaHull(double[] vetturaHull, double comX, double comY, double comZ) {
        if (vetturaHull == null || vetturaHull.length < 3) {
            this.hullPoints = null;
            return;
        }
        int n = (vetturaHull.length / 3) * 3;
        double[] out = new double[n];
        for (int i = 0; i < n; i += 3) {
            double xv = vetturaHull[i] - comX;
            double yv = vetturaHull[i + 1] - comY;
            double zv = vetturaHull[i + 2] - comZ;
            out[i] = -zv;
            out[i + 1] = yv;
            out[i + 2] = xv;
        }
        this.hullPoints = out;
    }
    public void resetState() {
        com.set(0.0, cgHeight, 0.0);
        q.identity();
        v.zero();
        w.zero();
        lastAx = 0.0;
        lastAy = 0.0;
        lastAz = 0.0;
        rollover = false;
        for (Wheel wh : wheels) {
            wh.omega = 0.0;
            wh.fx = 0.0;
            wh.fy = 0.0;
            wh.load = 0.0;
            wh.use = 0.0;
            wh.contact = true;
            wh.compression = 0.0;
        }
        syncMirror();
    }

    /** One 20 Hz tick: 4 substeps, as Vettura does. */
    public void step(double dt) {
        double h = dt / SUBSTEPS;
        for (int s = 0; s < SUBSTEPS; s++) {
            substep(h);
        }
        syncMirror();
    }

    private void syncMirror() {
        x = com.x;
        y = com.y;
        z = com.z;
        vx = v.x;
        vy = v.y;
        vz = v.z;
        yawRate = w.y;
        // Body axes in world coordinates.
        Vector3d fwd = q.transform(new Vector3d(1.0, 0.0, 0.0));
        Vector3d up = q.transform(new Vector3d(0.0, 1.0, 0.0));
        Vector3d left = q.transform(new Vector3d(0.0, 0.0, 1.0));
        yaw = Math.atan2(fwd.z, fwd.x);
        pitch = Math.asin(Math.max(-1.0, Math.min(1.0, fwd.y)));
        roll = -Math.asin(Math.max(-1.0, Math.min(1.0, left.y)));
        rollAngle = roll;
        pitchAngle = pitch;
    }

    private void substep(double h) {
        Matrix3d rot = q.get(new Matrix3d());
        Vector3d up = rot.transform(new Vector3d(0.0, 1.0, 0.0));
        Vector3d force = new Vector3d(0.0, -mass * G, 0.0);
        Vector3d torque = new Vector3d();

        double normalTotal = 0.0;
        boolean anyContact = false;
        boolean frontContact = false;
        boolean rearContact = false;
        boolean leftContact = false;
        boolean rightContact = false;
        double steer = Math.max(-maxSteer, Math.min(maxSteer, steerInput));

        ShellWorld.Ground ground = new ShellWorld.Ground();
        for (Wheel wh : wheels) {
            // Hub position: rest offset rotated, plus compression along body up.
            Vector3d r0 = rot.transform(new Vector3d(wh.lx, wh.ly, wh.lz));
            double hx = com.x + r0.x;
            double hy = com.y + r0.y;
            double hz = com.z + r0.z;
            // Wheel heading in the horizontal plane, for the 6-sample ground circle.
            double theta = wh.front ? steer : 0.0;
            Vector3d fwd3 = rot.transform(new Vector3d(Math.cos(theta), 0.0, Math.sin(theta)));
            double cnx = 0.0, cny = 1.0, cnz = 0.0;
            double cMin;
            if (world == null) {
                // Flat ground; keep the wheel-plane correction from up.y.
                cMin = groundY + wh.radius / Math.max(0.3, up.y);
            } else {
                cMin = wheelGround(wh, hx, hy, hz, fwd3.x, fwd3.z);
                if (Double.isNaN(cMin)) {
                    wh.contact = false;
                    wh.load = 0.0;
                    wh.fx = 0.0;
                    wh.fy = 0.0;
                    wh.use = 0.0;
                    wh.omega *= Math.max(0.0, 1.0 - 5.0 * h);
                    continue;
                }
                cnx = wheelNx;
                cny = wheelNy;
                cnz = wheelNz;
            }
            double reach = (cMin - hy) / Math.max(0.25, up.y);
            wh.contact = false;
            if (up.y < 0.3 || reach < -suspensionDroopTravel) {
                wh.load = 0.0;
                wh.fx = 0.0;
                wh.fy = 0.0;
                wh.use = 0.0;
                wh.omega *= Math.max(0.0, 1.0 - 5.0 * h);
                continue;
            }
            double t = Math.min(reach, suspensionBumpTravel);
            Vector3d n = new Vector3d(cnx, cny, cnz);
            double nLen = n.length();
            if (nLen < 1.0e-6) {
                n.set(0.0, 1.0, 0.0);
            } else {
                n.mul(1.0 / nLen);
            }
            // Contact point under the hub: position = r0 + up*t, minus radius*n.
            Vector3d r = new Vector3d(r0.x + up.x * t, r0.y + up.y * t, r0.z + up.z * t);
            Vector3d point = new Vector3d(com.x + r.x, com.y + r.y, com.z + r.z);
            Vector3d velAt = pointVelocity(r);
            double closing = -velAt.dot(n) / Math.max(0.3, up.dot(n));
            double load = suspensionStiffness * (suspensionStiffness > 0
                    ? mass * G * 0.25 / suspensionStiffness : 0.0) + t * suspensionStiffness
                    + suspensionDamping * closing;
            if (reach > suspensionBumpTravel) {
                load += suspensionBumpStiffness * (reach - suspensionBumpTravel);
            }
            load = Math.max(0.0, load);
            wh.load = load;
            wh.compression = t;
            if (load < 1.0) {
                wh.contact = false;
                wh.fx = 0.0;
                wh.fy = 0.0;
                wh.use = 0.0;
                continue;
            }
            wh.contact = true;
            anyContact = true;
            normalTotal += load;
            // The spring pushes the chassis up along body-up at the hub point
            // (missing this was why the 3D chassis fell through the ground in
            // the first run: the load was only used for the friction limit).
            Vector3d springForce = new Vector3d(up.x * load, up.y * load, up.z * load);
            force.add(springForce);
            torque.add(r.cross(springForce, new Vector3d()));
            if (wh.front) {
                frontContact = true;
            } else {
                rearContact = true;
            }
            if (wh.lz > 0.0) {
                leftContact = true;
            } else {
                rightContact = true;
            }

            // Contact patch: point - radius * n (ground normal).
            Vector3d patch = new Vector3d(point.x - n.x * wh.radius,
                    point.y - n.y * wh.radius, point.z - n.z * wh.radius);
            Vector3d rPatch = new Vector3d(patch.x - com.x, patch.y - com.y, patch.z - com.z);
            Vector3d velPatch = pointVelocity(rPatch);

            // Wheel forward and lateral directions in the contact plane.
            double theta2 = wh.front ? steer : 0.0;
            Vector3d fwd = rot.transform(new Vector3d(Math.cos(theta2), 0.0, Math.sin(theta2)));
            double fwdN = fwd.dot(n);
            Vector3d fwdPlane = new Vector3d(fwd.x - n.x * fwdN,
                    fwd.y - n.y * fwdN, fwd.z - n.z * fwdN);
            if (fwdPlane.lengthSquared() < 1.0e-9) {
                fwdPlane.set(rot.transform(new Vector3d(1.0, 0.0, 0.0)));
            }
            fwdPlane.normalize();
            Vector3d latPlane = new Vector3d(fwdPlane).cross(n);
            double vLong = velPatch.dot(fwdPlane);
            double vLat = velPatch.dot(latPlane);
            double vRef = Math.max(1.0, Math.abs(vLong));

            // Tyre: longitudinal slip ratio, lateral slip angle, friction circle.
            double maxF = tyreMu * load;
            double driveFactor = 1.0;
            if (this.topSpeed > 1.0) {
                double fs = Math.abs(v.x * rot.m00 + v.z * rot.m20);
                double over = fs - 0.92 * this.topSpeed;
                if (over > 0.0) {
                    driveFactor = Math.max(0.0, 1.0 - over / (0.08 * this.topSpeed));
                }
            }
            double drive = wh.driven ? throttle * driveTorque * driveFactor * (wh.front ? frontDriveShare : 1.0) : 0.0;
            double kSlip = maxF * tyreStiffness * wh.radius / vRef;
            double den = wheelInertia / h + kSlip * wh.radius;
            double num = wheelInertia / h * wh.omega + drive
                    + maxF * tyreStiffness * wh.radius * vLong / vRef;
            double omegaNext = num / den;
            double slip = (omegaNext * wh.radius - vLong) / vRef;
            double fx = Math.max(-1.0, Math.min(1.0, slip * tyreStiffness)) * maxF;
            double alpha = Math.atan2(vLat, vRef);
            double fy = -Math.max(-1.0, Math.min(1.0, alpha * cornerStiffness)) * maxF;
            double mag = Math.sqrt(fx * fx + fy * fy);
            if (mag > maxF && mag > 1.0e-9) {
                double k = maxF / mag;
                fx *= k;
                fy *= k;
            }
            wh.use = mag / Math.max(1.0, maxF);
            wh.slipRatio = slip;
            wh.slipAngle = alpha;
            if (brakeInput > 0.0) {
                double bt = brakeInput * brakeTorque;
                double next = wh.omega - Math.signum(wh.omega) * bt / wheelInertia * h;
                if (wh.omega != 0.0 && Math.signum(next) != Math.signum(wh.omega)) {
                    next = 0.0;
                }
                wh.omega = next;
            } else {
                wh.omega = omegaNext;
            }
            wh.fx = fx;
            wh.fy = fy;
            // Force at the contact patch: body-frame long/lat -> world.
            Vector3d f = new Vector3d(fwdPlane.x * fx + latPlane.x * fy,
                    fwdPlane.y * fx + latPlane.y * fy,
                    fwdPlane.z * fx + latPlane.z * fy);
            force.add(f);
            torque.add(rPatch.cross(f, new Vector3d()));
        }
        hullCollide();
        // Aero drag + rolling resistance: without them a truck off the throttle
        // coasts at full speed for ever (no engine braking in this model).
        double speed = v.length();
        double horiz = Math.hypot(v.x, v.z);
        if (speed > 1.0e-4 && horiz > 1.0e-4) {
            double drag = 0.5 * 1.2 * 1.0 * speed * speed;
            double roll = anyContact ? 0.015 * mass * G : 0.0;
            double resist = drag + roll;
            force.x -= v.x / horiz * resist;
            force.z -= v.z / horiz * resist;
        }
        rollover = !leftContact || !rightContact || !frontContact || !rearContact;
        // Body attitude: the CG has rolled past the edge of the wheel track.
        double rollLimit = Math.atan2(track * 0.5, Math.max(0.05, cgHeight));
        if (Math.abs(roll) > rollLimit) {
            rollover = true;
        }
        lastFrontUse = 0.0;
        lastRearUse = 0.0;
        for (Wheel wh : wheels) {
            if (wh.front) {
                lastFrontUse = Math.max(lastFrontUse, wh.use);
            } else {
                lastRearUse = Math.max(lastRearUse, wh.use);
            }
        }
        lastAx = force.x / mass;
        lastAy = force.z / mass;
        lastAz = (normalTotal - mass * G) / mass;

        // Integrate the rigid body.
        v.add(force.x / mass * h, force.y / mass * h, force.z / mass * h);
        w.add(invInertia(torque).mul(h));
        com.add(v.x * h, v.y * h, v.z * h);
        // Quaternion from angular velocity: dq = 0.5 * (0, w) * q * dt.
        Quaterniond spin = new Quaterniond(w.x * h * 0.5, w.y * h * 0.5, w.z * h * 0.5, 0.0);
        spin.mul(q);
        q.x += spin.x;
        q.y += spin.y;
        q.z += spin.z;
        q.w += spin.w;
        q.normalize();
    }

    // ---- ground query --------------------------------------------------------
    private double wheelNx;
    private double wheelNy = 1.0;
    private double wheelNz;

    /**
     * Six-point ground circle across the wheel width (Vettura's wheelGround):
     * each sample is lifted by sqrt(r^2 - off^2), the highest contact wins and
     * its normal is the contact-circle normal.  Returns the hub-centre height
     * at contact (cMin) or NaN when nothing is under the wheel.
     */
    private double wheelGround(Wheel wh, double x, double y, double z, double hx, double hz) {
        double radius = Math.max(0.05, wh.radius);
        double len = Math.hypot(hx, hz);
        if (len > 1.0e-6) {
            hx /= len;
            hz /= len;
        }
        double hint = y - radius;
        double top = y + suspensionBumpTravel + 0.25;
        double bottom = y - suspensionDroopTravel - radius - 0.6;
        ShellWorld.Ground g = new ShellWorld.Ground();
        if (!world.ground(x, z, hint, top, bottom, g)) {
            return Double.NaN;
        }
        double best = Double.NEGATIVE_INFINITY;
        if (g.found) {
            best = g.height + radius / Math.max(0.3, g.ny);
            wheelNx = g.nx;
            wheelNy = g.ny;
            wheelNz = g.nz;
        }
        for (double k : SAMPLES) {
            double off = k * radius;
            if (!world.ground(x + hx * off, z + hz * off, hint, top, bottom, g) || !g.found) {
                continue;
            }
            double lift = Math.sqrt(Math.max(0.0, radius * radius - off * off));
            double centre = g.height + lift;
            if (centre > best + 0.005) {
                best = centre;
                wheelNx = -hx * off / radius;
                wheelNy = lift / radius;
                wheelNz = -hz * off / radius;
            }
        }
        return best == Double.NEGATIVE_INFINITY ? Double.NaN : best;
    }

    // ---- hull collision ------------------------------------------------------
    /** Impulse at offset r: dV = j/m, dW = I^-1 (r x j). */
    private void applyImpulse(Vector3d r, double jx, double jy, double jz) {
        v.add(jx / mass, jy / mass, jz / mass);
        w.add(invInertia(new Vector3d(r.y * jz - r.z * jy,
                r.z * jx - r.x * jz, r.x * jy - r.y * jx)));
    }

    /** Effective inverse mass along n at offset r: 1/m + n . ((I^-1 (r x n)) x r). */
    private double effectiveMass(Vector3d r, Vector3d n) {
        Vector3d c = invInertia(new Vector3d(r.y * n.z - r.z * n.y,
                r.z * n.x - r.x * n.z, r.x * n.y - r.y * n.x));
        Vector3d e = new Vector3d(c.y * r.z - c.z * r.y,
                c.z * r.x - c.x * r.z, c.x * r.y - c.y * r.x);
        return 1.0 / mass + n.x * e.x + n.y * e.y + n.z * e.z;
    }

    /**
     * Hull points against the world (Vettura's hull()): positional push-out
     * 80 % of the penetration (capped at 0.2 m), then a restitution-0.15 normal
     * impulse and a friction impulse capped at half of it.
     */
    private void hullCollide() {
        if (world == null || hullPoints == null) {
            return;
        }
        Matrix3d rot = q.get(new Matrix3d());
        ShellWorld.Push push = new ShellWorld.Push();
        for (int i = 0; i + 2 < hullPoints.length; i += 3) {
            Vector3d r = rot.transform(new Vector3d(hullPoints[i], hullPoints[i + 1], hullPoints[i + 2]));
            if (!world.solid(com.x + r.x, com.y + r.y, com.z + r.z, push)) {
                continue;
            }
            Vector3d n = new Vector3d(push.nx, push.ny, push.nz);
            if (!(n.lengthSquared() > 1.0e-12) || !Double.isFinite(push.depth)) {
                continue;
            }
            n.normalize();
            double move = Math.min(Math.max(0.0, push.depth), 0.2) * 0.8;
            com.add(n.x * move, n.y * move, n.z * move);
            Vector3d vp = pointVelocity(r);
            double vn = vp.dot(n);
            if (vn >= 0.0) {
                continue;
            }
            double light = push.mass > 0.0 ? 1.0 / push.mass : 0.0;
            double k1 = effectiveMass(r, n) + light;
            double j = -1.15 * vn / k1;
            applyImpulse(r, n.x * j, n.y * j, n.z * j);
            Vector3d vt = new Vector3d(vp.x - n.x * vn, vp.y - n.y * vn, vp.z - n.z * vn);
            double tl = vt.length();
            if (tl > 1.0e-6) {
                vt.mul(1.0 / tl);
                double kt = effectiveMass(r, vt) + light;
                double jt = Math.min(tl / kt, 0.5 * j);
                applyImpulse(r, -vt.x * jt, -vt.y * jt, -vt.z * jt);
            }
        }
    }
    /**
     * External impulse on the chassis (world frame): linear impulse (N s) at
     * the CG plus an angular impulse (N m s) about the CG.  Used by the
     * two-way coupling: the soft shell anchors push back on the frame.
     */
    public void applyImpulse(double ix, double iy, double iz,
                             double tix, double tiy, double tiz) {
        v.add(ix / mass, iy / mass, iz / mass);
        w.add(invInertia(new Vector3d(tix, tiy, tiz)));
    }

    /** World torque -> body frame, divide by inertia diag, back to world. */
    private Vector3d invInertia(Vector3d t) {
        Vector3d body = q.conjugate(new Quaterniond()).transform(new Vector3d(t));
        body.set(body.x / ix, body.y / iy, body.z / iz);
        return q.transform(body);
    }

    private Vector3d pointVelocity(Vector3d r) {
        return new Vector3d(v.x + w.y * r.z - w.z * r.y,
                v.y + w.z * r.x - w.x * r.z,
                v.z + w.x * r.y - w.y * r.x);
    }

    public double forwardSpeed() {
        Vector3d fwd = q.transform(new Vector3d(1.0, 0.0, 0.0));
        return v.x * fwd.x + v.y * fwd.y + v.z * fwd.z;
    }

    public double lateralSpeed() {
        Vector3d left = q.transform(new Vector3d(0.0, 0.0, 1.0));
        return v.x * left.x + v.y * left.y + v.z * left.z;
    }
}
