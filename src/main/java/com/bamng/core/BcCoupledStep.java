package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import org.joml.Quaternionf;
import org.joml.Vector3d;

/** One time owner for the suspension, truss, lattice and contact reactions.
 * Each outer tick consumes exactly 100 truss steps and at most 80 shell
 * steps. Synchronization frequency changes without changing either dt.
 */
public final class BcCoupledStep {
    private final BcShell shell;
    private final Quaternionf orientation=new Quaternionf();
    private final Vector3d origin=new Vector3d();
    private final VoxelSnapshot.Hit hit=new VoxelSnapshot.Hit();
    public int slices;
    public long shellNanos;
    public double incoming;
    private int hold;
    private double[] tickStart;

    BcCoupledStep(BcShell shell) { this.shell=shell; }

    private boolean approaching(BcVehicle v,VoxelSnapshot snap) {
        if(snap==null) return false;
        double sx=v.vx*BcDrive.TICK,sz=v.vz*BcDrive.TICK;
        // A 7 km/h impact traverses 97 mm in one tick, several times
        // the yield travel. Ignore only sub-millimetre drift.
        if(sx*sx+sz*sz<1e-6) return false;
        boolean[] lost=shell.world.detachedMask();
        for(var n:shell.world.nodes) {
            if(lost!=null && lost[n.index]) continue;
            var p=n.position;
            if(snap.sweep(p.x,p.y,p.z,sx,0,sz,hit) && (hit.axis==1 || hit.axis==3)
                    && !snap.groundSeam(hit,p.x,p.y,p.z,sx,0,sz)) return true;
        }
        return false;
    }

    @FunctionalInterface
    public interface Sample {
        void accept(BcVehicle vehicle,BcShell shell,double elapsed);
    }

    public void tick(BcVehicle v,VehiclePhysics physics,VoxelSnapshot snap,
                     double drive,double brake,double x,double y,double z,
                     Quaternionf spawn,Quaternionf previous) {
        tick(v,physics,snap,drive,brake,x,y,z,spawn,previous,null);
    }

    public void tick(BcVehicle v,VehiclePhysics physics,VoxelSnapshot snap,
                     double drive,double brake,double x,double y,double z,
                     Quaternionf spawn,Quaternionf previous,Sample observer) {
        v.computePose();
        // Network interpolation and seat changes can move the entity independently
        // of the truss. Only integrate displacement between two physical poses.
        VetturaBridge.writeBackSoft(v,physics);
        physics.origin(origin);
        x=origin.x; y=origin.y; z=origin.z;
        double startX=x,startZ=z;
        v.recenter(x,y,z);
        if(approaching(v,snap)) hold=2;
        // Resolve side/roof support every 10 ms during rollover.
        // Five slices divide both the 20 truss batches and 80 shell steps.
        slices=hold>0 ? 20 : (snap!=null && v.upY<0.6 ? 5 : 1);
        if(hold>0)hold--;
        double dt=BcDrive.TICK/slices;
        double plastic=0,mount=0,beam=0,supplied=0,used=0,lag=0;
        int count=0;
        String part=null;
        shellNanos=0;
        incoming=Double.NaN;
        // Vehicle contacts run once after all wall/rollover slices.
        // Preserve their full sweep while wall CCD uses slice-local history.
        if(slices>1) {
            if(tickStart==null || tickStart.length!=3*shell.world.nodes.size())
                tickStart=new double[3*shell.world.nodes.size()];
            for(var n:shell.world.nodes) {
                int k=3*n.index;
                tickStart[k]=n.position.x; tickStart[k+1]=n.position.y; tickStart[k+2]=n.position.z;
            }
        }
        for(int i=0;i<slices;i++) {
            double approach=Math.hypot(v.vx,v.vz);
            if(snap!=null)snap.localTo(v);
            try { BcDrive.advance(v.kernel,snap,drive,brake,slices,i==0); }
            finally { if(snap!=null)snap.worldSpace(); }
            v.computePose();
            VetturaBridge.writeBackSoft(v,physics);
            physics.origin(origin);
            long before=System.nanoTime();
            shell.carry(origin.x,origin.y,origin.z,orientation.set(physics.q).normalize(),spawn,previous,snap);
            shell.shiftX=(float)(origin.x-x); shell.shiftY=(float)(origin.y-y); shell.shiftZ=(float)(origin.z-z);
            shell.step(dt,80/slices,snap,v);
            shell.react(v,dt);
            shellNanos+=System.nanoTime()-before;
            if(observer!=null) observer.accept(v,shell,dt*(i+1));
            x=origin.x; y=origin.y; z=origin.z;
            if(shell.contactPart!=null) part=shell.contactPart;
            if(Double.isNaN(incoming) && (shell.plasticWork>0 || shell.transferredWork>0)) incoming=approach;
            count+=shell.solvedSubsteps; lag=Math.max(lag,shell.maxLag);
            beam+=shell.beamWork; mount+=shell.mountWork; plastic+=shell.plasticWork;
            supplied+=shell.availableWork; used+=shell.transferredWork;
        }
        VetturaBridge.writeBackSoft(v,physics);
        if(slices>1) for(var n:shell.world.nodes) {
            int k=3*n.index;
            n.previous.set(tickStart[k],tickStart[k+1],tickStart[k+2]);
        }
        v.pairCorrected=false;
        v.tickX=x-startX; v.tickZ=z-startZ;
        shell.contactPart=part;
        shell.solvedSubsteps=count; shell.maxLag=lag; shell.beamWork=beam;
        shell.mountWork=mount; shell.plasticWork=plastic;
        shell.transferredWork=used; shell.availableWork=supplied;
    }
}
