package com.bamng.core;

import java.nio.file.Files;
import java.nio.file.Path;
import org.joml.Quaternionf;

public final class BcOptionsCheck {
    public static void main(String[] args) throws Exception {
        Path path=Files.createTempFile(Path.of("build"),"legacy-bc-",".properties");
        Files.writeString(path,"profile_version=2\nbc_physics=false\nown_physics=false\n"
                +"preset=soft\nregion.hood=0.35\nenabled=false\n");
        VnodoConfig.setConfigPath(path);
        VnodoConfig.load();
        if (!VnodoConfig.bcPhysics() || !VnodoConfig.ownPhysics() || VnodoConfig.enabled()
                || VnodoConfig.value("hood")!=0.35) throw new AssertionError("legacy profile");
        var body=BcRegression.spawn(new Quaternionf());
        var shell=new BcShell(body);
        var baseline=body.world.beams.stream().map(b->java.util.List.of(b.beamDeform,b.beamSpring,b.beamStrength)).toList();
        body.applyTuning();
        body.applyTuning();
        if (!baseline.equals(body.world.beams.stream().map(b->java.util.List.of(b.beamDeform,b.beamSpring,b.beamStrength)).toList()))
            throw new AssertionError("repeated tuning changed material");
        var before=shell.kernel.deform.clone();
        VnodoConfig.setValue("hood",1.35);
        body.applyTuning();
        shell.refreshMaterial();
        if (java.util.Arrays.equals(before,shell.kernel.deform)) throw new AssertionError("slider inactive");
        shell.folds.update(body.world,body.baseY);
        if (shell.folds.count()!=0) throw new AssertionError("folded at spawn");
        if(VnodoConfig.boxMillimeters()!=250)throw new AssertionError("legacy box size");
        VnodoConfig.cycleBoxSize();
        VnodoConfig.saveIfDirty();
        VnodoConfig.load();
        if(VnodoConfig.boxMillimeters()!=125)throw new AssertionError("persist box size");
        if (VnodoConfig.value("hood")!=1.35 || !VnodoConfig.bcPhysics()) throw new AssertionError("roundtrip");
        System.out.println("CHECK legacy profile, live slider, clean spawn and reload OK");
    }
}
