package com.bamng.core;

/**
 * World queries the 3D chassis needs: a ground probe under a wheel and a
 * point-solid test for the hull.  Same shape as Vettura's VehicleWorld, our own
 * interface so the physics core stays free of Minecraft types.
 */
public interface ShellWorld {
    /**
     * Ground under (x, z), searched between yBottom and yTop with yHint as the
     * expected surface.  Returns true when the question was answerable (out.found
     * says whether something was hit).
     */
    boolean ground(double x, double z, double yHint, double yTop, double yBottom, Ground out);

    /**
     * Is the point inside a solid?  When it is, out gets the push-out normal,
     * the penetration depth and (for moving solids) the solid's mass / velocity.
     */
    boolean solid(double x, double y, double z, Push out);

    final class Ground {
        public double height;
        public double nx;
        public double ny = 1.0;
        public double nz;
        public double grip = 1.0;
        public boolean found;

        public void set(double height, double nx, double ny, double nz, double grip) {
            this.height = height;
            this.nx = nx;
            this.ny = ny;
            this.nz = nz;
            this.grip = grip;
            this.found = true;
        }

        public void none() {
            this.found = false;
        }
    }

    final class Push {
        public double nx;
        public double ny = 1.0;
        public double nz;
        public double depth;
        /** 0 = static world; >0 = moving body with this mass and velocity. */
        public double mass;
        public double vx;
        public double vy;
        public double vz;
        public Object other;

        public void set(double nx, double ny, double nz, double depth) {
            this.nx = nx;
            this.ny = ny;
            this.nz = nz;
            this.depth = depth;
            this.mass = 0.0;
            this.vx = 0.0;
            this.vy = 0.0;
            this.vz = 0.0;
            this.other = null;
        }
    }
}
