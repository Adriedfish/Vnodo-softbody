package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.Drivetrain;
import com.antaurora.vettura.vehicle.physics.VehicleInput;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;

/** Exercise real ignition, clutch and automatic gearbox with measured wheel slip. */
public final class BcPowertrainCheck {
    private static boolean argsCruise = Boolean.getBoolean("vnodo.probe.cruise");
    public static void main(String[] args) {
        String path=System.getProperty("vnodo.test.profile");
        if(path!=null) {
            VnodoConfig.setConfigPath(java.nio.file.Path.of(path));
            VnodoConfig.load();
        }
        run(false);
        run(true);
    }

    private static void run(boolean reverse) {
        var spec = VehicleSpec.T15;
        var dt = new Drivetrain(spec);
        dt.autoShift = true;
        var k = BcVehicleFactory.build(spec);
        var v = new BcVehicle(k);
        var assist=new BcInGame.ShiftAssist();
        var axle=new BcInGame.AxleFilter();
        var launch=new BcInGame.Launch();
        var snap = new VoxelSnapshot();
        boolean coupled=Boolean.getBoolean("vnodo.test.coupled");
        var q=new org.joml.Quaternionf().rotationY((float)(-Math.PI/2));
        var prev=new org.joml.Quaternionf(q);
        var origin=new org.joml.Vector3d();
        var physics=new com.antaurora.vettura.vehicle.physics.VehiclePhysics(spec);
        var shell=coupled ? new BcShell(BcRegression.spawn(q)) : null;
        if(coupled) {
            BcInGame.placeVehicle(v,q,0,0,0,spec.comX,spec.comY,spec.comZ);
            v.computePose();
        }
        double peak = 0;
        double previous=0, variation=0; int samples=0;
        double[] first=new double[spec.gears.length+1], best=new double[first.length];
        java.util.Arrays.fill(first,Double.NaN);
        int topGear = 0;
        int downshifts = 0;
        int ticks = reverse ? 190 : 1800;
        boolean cruise = !reverse && argsCruise;
        if (cruise) ticks+=400;
        long[] ns=new long[ticks-60];
        for (int t=0; t<ticks; t++) {
            long start=System.nanoTime();
            int x=(int)Math.floor(v.comX), z=(int)Math.floor(v.comZ);
            snap.clear();
            snap.build(x-4,-3,z-4,x+4,3,z+4,(a,b,c,d)->b<0 ? 1:0);
            float pedal = t>=1800 ? 0.35f : t>=50 ? 1:0;
            VehicleInput input = new VehicleInput(reverse ? 0:pedal, reverse ? pedal:0,
                    0,false,0,false,true,true,true);
            double speed = v.speedForward;
            if (t==0) System.out.println("CHECK gears="+java.util.Arrays.toString(spec.gears)+" top="+spec.topSpeed+" cut="+spec.cutRpm);
            if (t==0) System.out.printf("CHECK mass=%.1f drag=%.3f%n",spec.mass,spec.drag);
            input = dt.direction(input,speed);
            double omega = axle.sample(k);
            if (!reverse && dt.gear>0 && !dt.shifting() && t<1800) {
                int g=dt.gear;
                if (Double.isNaN(first[g])) first[g]=speed;
                best[g]=Math.max(best[g],speed);
            }
            int before=dt.gear;
            input=assist.shiftInput(dt,spec,input,speed,omega);
            dt.controls(input,speed,omega);
            BcInGame.holdUpshift(dt,before,spec.shiftTime);
            double drive = dt.wheelForce(dt.clutchTorque(omega,0.05,speed));
            drive=launch.apply(drive,speed,input.brake(),dt.running && dt.pedal>0 && drive*dt.gear>0);
            if (!reverse && t%300==299) System.out.printf("CHECK rpm=%.0f drive=%.1f wheel=%.1f%n",dt.rpm(),drive,omega*spec.radius);
            if (!reverse && t>60 && dt.gear==2 && !dt.shifting()) {
                variation+=Math.abs(drive-previous);
                samples++;
            }
            previous=drive;
            if (!reverse && t%300==299) System.out.printf("CHECK tick=%d speed=%.2f gear=%d meanDeltaF=%.0f%n",t,speed,dt.gear,variation/Math.max(1,samples));
            if(coupled) {
                shell.simulation.tick(v,physics,snap,drive,input.brake(),origin.x,origin.y,origin.z,q,prev);
                physics.origin(origin);
                if(!shell.kernel.finite() || shell.world.damage.brokenBeamCount()!=0)
                    throw new AssertionError("flat road damage at "+t);
            } else BcInGame.advance(k,snap,drive,input.brake());
            v.computePose();
            dt.engine(dt.clutchFor(drive),0.05,speed);
            dt.endTick();
            if (!reverse && before!=dt.gear) System.out.printf("CHECK t=%d gear=%d speed=%.1f hold=%.1f%n",t,dt.gear,speed,dt.manualHold);
            if (t<1800 && dt.gear<topGear && dt.gear>0) downshifts++;
            topGear=Math.max(topGear,dt.gear);
            peak=Math.max(peak,Math.abs(v.speedForward));
            if(t>=60)ns[t-60]=System.nanoTime()-start;
        }
        java.util.Arrays.sort(ns);
        System.out.printf("TIMING coupled=%b ticks=%d median=%.2fms p95=%.2fms max=%.2fms over50ms=%d%n",
            coupled,ns.length,ns[ns.length/2]*1e-6,ns[ns.length*95/100]*1e-6,
            ns[ns.length-1]*1e-6,java.util.Arrays.stream(ns).filter(n->n>50000000).count());
        System.out.printf("CHECK reverse=%b running=%b gear=%d peak=%.2f end=%.2f%n",
                reverse,dt.running,dt.gear,peak,v.speedForward);
        System.out.println("CHECK ticks below prior gear="+downshifts);
        if (!reverse) for (int i=1;i<first.length;i++)
            System.out.printf("CHECK gear %d start %.2f best %.2f%n",i,first[i],best[i]);
        if (!reverse) for (int i=1;i<first.length;i++)
            if (!(best[i]>first[i]+0.5)) throw new AssertionError("no acceleration in gear "+i);
        if (!k.finite() || !dt.running || (reverse ? v.speedForward >= -1 :
                topGear < 3 || downshifts>0 || (!cruise && v.speedForward < 22) || samples==0 || variation/samples>550 || v.speedForward < 0.7 * peak))
            throw new AssertionError("powertrain");
    }
}
