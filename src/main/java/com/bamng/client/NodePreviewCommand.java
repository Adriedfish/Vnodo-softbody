package com.bamng.client;

import com.antaurora.vettura.vehicle.PickupTruckEntity;
import com.bamng.BamngMod;
import net.minecraft.client.Minecraft;
import net.minecraft.commands.Commands;
import net.minecraft.network.chat.ClickEvent;
import net.minecraft.network.chat.Component;
import net.minecraft.world.entity.Entity;
import net.minecraftforge.api.distmarker.Dist;
import net.minecraftforge.client.event.RegisterClientCommandsEvent;
import net.minecraftforge.entity.PartEntity;
import net.minecraftforge.eventbus.api.SubscribeEvent;
import net.minecraftforge.fml.common.Mod;
import org.joml.Quaternionf;

import java.util.Comparator;
import java.util.concurrent.CompletableFuture;

@Mod.EventBusSubscriber(modid=BamngMod.MODID, value=Dist.CLIENT)
public final class NodePreviewCommand {
    private static boolean busy;

    @SubscribeEvent
    public static void register(RegisterClientCommandsEvent event) {
        event.getDispatcher().register(Commands.literal("vnodo_nodes").executes(ctx -> capture()));
    }

    private static PickupTruckEntity truck(Entity entity) {
        if (entity instanceof PartEntity<?> part) entity=part.getParent();
        return entity instanceof PickupTruckEntity t && t.isAlive()
                && BamngVetturaPhysicsClient.skinBodyFor(t)!=null ? t : null;
    }

    private static int capture() {
        var mc=Minecraft.getInstance();
        var player=mc.player;
        if (player==null || mc.level==null) return 0;
        if (busy) {
            player.displayClientMessage(Component.literal("Vnodo 正在保存上一张节点图"),false);
            return 0;
        }
        var target=truck(player.getVehicle());
        if (target==null) target=truck(mc.crosshairPickEntity);
        if (target==null) target=mc.level.getEntitiesOfClass(PickupTruckEntity.class,
                player.getBoundingBox().inflate(12), t -> t.distanceToSqr(player)<=144 && truck(t)!=null)
                .stream().min(Comparator.comparingDouble(t -> t.distanceToSqr(player))).orElse(null);
        if (target==null) {
            player.displayClientMessage(Component.literal("未找到活动的 Vnodo 车辆，请坐进车内或靠近车辆"),false);
            return 0;
        }
        NodePreview snapshot;
        try {
            snapshot=new NodePreview(BamngVetturaPhysicsClient.skinBodyFor(target),
                    target.orientation(1f,new Quaternionf()),target.getX(),target.getY(),target.getZ());
        } catch (IllegalStateException e) {
            player.displayClientMessage(Component.literal("没有可用节点，请等车辆生成完毕再试"),false);
            return 0;
        }
        var dir=mc.gameDirectory.toPath().resolve("screenshots").resolve("vnodo");
        int id=target.getId();
        busy=true;
        CompletableFuture.supplyAsync(() -> {
            try { return snapshot.save(dir); }
            catch (java.io.IOException e) { throw new java.util.concurrent.CompletionException(e); }
        }).whenComplete((file,error) -> mc.execute(() -> {
            busy=false;
            if (error!=null) {
                BamngMod.LOGGER.error("Vnodo node preview export failed",error);
                if (mc.player==player) player.displayClientMessage(Component.literal("节点图保存失败，请检查日志"),false);
            } else if (mc.player==player) {
                var link=Component.literal("screenshots/vnodo/"+file.getFileName())
                        .withStyle(s -> s.withUnderlined(true).withClickEvent(
                                new ClickEvent(ClickEvent.Action.OPEN_FILE,file.toAbsolutePath().toString())));
                player.displayClientMessage(Component.literal("车辆 #"+id+" · "+snapshot.size()+" 个节点 · "
                        +snapshot.beamCount()+" 根梁  ").append(link),false);
            }
        }));
        return 1;
    }
}
