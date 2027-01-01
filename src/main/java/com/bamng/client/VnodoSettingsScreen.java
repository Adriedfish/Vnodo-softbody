package com.bamng.client;

import com.bamng.core.VnodoConfig;
import net.minecraft.client.gui.GuiGraphics;
import net.minecraft.client.gui.components.AbstractSliderButton;
import net.minecraft.client.gui.components.Button;
import net.minecraft.client.gui.screens.Screen;
import net.minecraft.network.chat.Component;

import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

/** Vanilla options layout, including keyboard navigation and narrated sliders. */
public final class VnodoSettingsScreen extends Screen {
    private final Screen parent;
    private final RegionSlider[] sliders = new RegionSlider[VnodoConfig.REGIONS.length];
    private Button preset;
    private int titleY;

    public VnodoSettingsScreen(Screen parent) {
        super(label("title"));
        this.parent=parent;
    }

    private static Component label(String name) {
        return Component.translatable("vnodo.settings."+name);
    }

    private Button button(int x,int y,int width,Component text,Button.OnPress click) {
        return addRenderableWidget(Button.builder(text,click).bounds(x,y,width,20).build());
    }

    private void toggle(int x,int y,int w,String key,BooleanSupplier get,Consumer<Boolean> set) {
        button(x,y,w,label(key+(get.getAsBoolean()?".on":".off")),b -> {
            set.accept(!get.getAsBoolean());
            b.setMessage(label(key+(get.getAsBoolean()?".on":".off")));
        });
    }

    private Component boxText() {
        return label("box").copy().append("  "+VnodoConfig.boxMillimeters()+" mm");
    }

    private Component presetText() {
        return label("preset").copy().append("  ").append(label("preset."+VnodoConfig.preset()));
    }

    private Component sourceText() {
        return label("source").copy().append("  ").append(VnodoConfig.source().equals("vnodo")?"Vnodo":"Vettura");
    }

    @Override protected void init() {
        int w=Math.min(150,(width-18)/2);
        int left=width/2-w-5, right=width/2+5;
        int gap=Math.min(25,Math.max(20,(height-48)/7));
        int y=(height-7*gap-20)/2+8;
        titleY=Math.max(3,y-19);
        toggle(left,y,w,"enabled",VnodoConfig::enabled,value -> {
            VnodoConfig.setEnabled(value);
            BamngVetturaPhysicsClient.applyTuning();
        });
        button(right,y,w,sourceText(),b -> {
            VnodoConfig.setSource(VnodoConfig.source().equals("vnodo")?"vettura":"vnodo");
            b.setMessage(sourceText());
        });
        toggle(left,y+gap,w,"debug_hud",VnodoConfig::debugHud,VnodoConfig::setDebugHud);
        toggle(right,y+gap,w,"verbose_log",VnodoConfig::verboseTrace,VnodoConfig::setVerboseTrace);
        preset=button(left,y+2*gap,w,presetText(),b -> {
            VnodoConfig.applyPreset(switch(VnodoConfig.preset()) {
                case "default" -> "soft";
                case "soft" -> "hard";
                default -> "default";
            });
            BamngVetturaPhysicsClient.applyTuning();
            for (var slider:sliders) slider.sync();
            b.setMessage(presetText());
        });
        button(right,y+2*gap,w,boxText(),b -> {
            VnodoConfig.cycleBoxSize();
            b.setMessage(boxText());
        });
        preset.active=!VnodoConfig.PHYSICS_LOCKED;
        for (int i=0;i<sliders.length;i++) {
            sliders[i]=addRenderableWidget(new RegionSlider(i%2==0?left:right,
                    y+(3+i/2)*gap,w,VnodoConfig.REGIONS[i]));
        }
        button(right,y+6*gap,w,label("reset"),b -> {
            VnodoConfig.reset();
            BamngVetturaPhysicsClient.applyTuning();
            rebuildWidgets();
        });
        button(width/2-100,y+7*gap,200,Component.translatable("gui.done"),b -> onClose());
    }

    private final class RegionSlider extends AbstractSliderButton {
        private final String region;
        RegionSlider(int x,int y,int w,String region) {
            super(x,y,w,20,Component.empty(),0);
            this.region=region;
            active=!VnodoConfig.PHYSICS_LOCKED;
            sync();
        }
        void sync() {
            value=(VnodoConfig.value(region)-0.10)/1.40;
            updateMessage();
        }
        @Override protected void updateMessage() {
            setMessage(Component.translatable("vnodo.part."+region)
                    .append("  "+Math.round(10+140*value)+"%"));
        }
        @Override protected void applyValue() {
            VnodoConfig.setValue(region,Math.round(10+140*value)/100.0);
            BamngVetturaPhysicsClient.applyTuning();
            preset.setMessage(presetText());
        }
    }

    @Override public void render(GuiGraphics graphics,int mouseX,int mouseY,float partialTick) {
        renderBackground(graphics);
        graphics.drawCenteredString(font,title,width/2,titleY,0xFFFFFF);
        super.render(graphics,mouseX,mouseY,partialTick);
    }

    @Override public void onClose() { minecraft.setScreen(parent); }

    @Override public void removed() {
        VnodoConfig.saveIfDirty();
        super.removed();
    }
}
