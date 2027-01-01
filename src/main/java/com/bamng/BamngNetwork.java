package com.bamng;

import com.antaurora.vettura.vehicle.PickupTruckEntity;
import com.antaurora.vettura.vehicle.VehicleDamage;
import com.bamng.entity.SoftBodyVehicleEntity;
import com.bamng.core.VnodoServerField;
import net.minecraft.network.FriendlyByteBuf;
import net.minecraft.resources.ResourceLocation;
import net.minecraft.server.level.ServerPlayer;
import net.minecraftforge.network.NetworkDirection;
import net.minecraftforge.network.NetworkEvent;
import net.minecraftforge.network.NetworkRegistry;
import net.minecraftforge.network.simple.SimpleChannel;

import java.util.UUID;
import java.util.function.Supplier;

public final class BamngNetwork {
    private static final String VERSION = "1";
    public static final SimpleChannel CHANNEL = NetworkRegistry.newSimpleChannel(
            new ResourceLocation(BamngMod.MODID, "main"),
            () -> VERSION,
            VERSION::equals,
            VERSION::equals
    );

    private BamngNetwork() {
    }

    public static void register() {
        int id = 0;
        CHANNEL.messageBuilder(DriveMessage.class, id++, NetworkDirection.PLAY_TO_SERVER)
                .encoder(DriveMessage::encode)
                .decoder(DriveMessage::new)
                .consumerMainThread(DriveMessage::handle)
                .add();
        CHANNEL.messageBuilder(CollisionFieldMessage.class, id++, NetworkDirection.PLAY_TO_SERVER)
                .encoder(CollisionFieldMessage::encode)
                .decoder(CollisionFieldMessage::new)
                .consumerMainThread(CollisionFieldMessage::handle)
                .add();
        CHANNEL.messageBuilder(GlassShatterMessage.class, id++, NetworkDirection.PLAY_TO_SERVER)
                .encoder(GlassShatterMessage::encode)
                .decoder(GlassShatterMessage::new)
                .consumerMainThread(GlassShatterMessage::handle)
                .add();
        CHANNEL.messageBuilder(PartKnockOffMessage.class, id++, NetworkDirection.PLAY_TO_SERVER)
                .encoder(PartKnockOffMessage::encode)
                .decoder(PartKnockOffMessage::new)
                .consumerMainThread(PartKnockOffMessage::handle)
                .add();
    }

    public static void sendDrive(int entityId, float throttle, float brake, float steer) {
        CHANNEL.sendToServer(new DriveMessage(entityId, throttle, brake, steer));
    }

    /**
     * Publish the client Vnodo crush field to the server.  An empty field is
     * the repair/clear signal; it removes the server shadow and lets Vettura
     * own the boxes again.
     */
    public static void sendCollisionField(UUID uuid, int version, float[] field) {
        if (uuid == null) {
            return;
        }
        CHANNEL.sendToServer(new CollisionFieldMessage(uuid, version,
                field == null ? new float[0] : field));
    }

    /**
     * Shatter Vettura panes through the server copy of the damage record.  The
     * glass array is part of the synced DAMAGE tag, so calling set() on the
     * client would be overwritten by the next sync; the server is the only
     * place that both persists and broadcasts it.
     */
    public static void sendGlassShatter(int entityId, int mask) {
        CHANNEL.sendToServer(new GlassShatterMessage(entityId, mask));
    }

    /**
     * Ask the server to drop one authored Vettura part after a Vnodo hinge or
     * wheel tether group tears.  The server handler only accepts a rider of
     * that truck and revalidates {@code has()} / {@code lost()} before
     * calling Vettura's own {@code devKnockOff()}; the client never edits the
     * damage record directly.
     */
    public static void sendPartKnockOff(int entityId, int partOrdinal) {
        CHANNEL.sendToServer(new PartKnockOffMessage(entityId, partOrdinal));
    }

    public record PartKnockOffMessage(int entityId, int partOrdinal) {
        public PartKnockOffMessage(FriendlyByteBuf buf) {
            this(buf.readVarInt(), buf.readVarInt());
        }

        public void encode(FriendlyByteBuf buf) {
            buf.writeVarInt(this.entityId);
            buf.writeVarInt(this.partOrdinal);
        }

        public void handle(Supplier<NetworkEvent.Context> supplier) {
            NetworkEvent.Context context = supplier.get();
            ServerPlayer player = context.getSender();
            if (player == null) {
                context.setPacketHandled(true);
                return;
            }
            net.minecraft.world.entity.Entity entity = player.level().getEntity(this.entityId);
            // Requiring the player to be seated meant every part the soft shell
            // tore off was ignored the moment they stepped out to look at it.
            // Being near the truck is enough; the part state is still
            // revalidated below.
            if (!(entity instanceof PickupTruckEntity truck) || !truck.isAlive()
                    || player.distanceToSqr(truck) > 64.0 * 64.0) {
                context.setPacketHandled(true);
                return;
            }
            VehicleDamage.Part[] parts = VehicleDamage.Part.values();
            if (this.partOrdinal < 0 || this.partOrdinal >= parts.length) {
                context.setPacketHandled(true);
                return;
            }
            var part = parts[this.partOrdinal];
            if (truck.damage().has(part) && !truck.damage().lost(part)) {
                truck.damage().devKnockOff(part);
            }
            context.setPacketHandled(true);
        }
    }

    public record GlassShatterMessage(int entityId, int mask) {
        public GlassShatterMessage(FriendlyByteBuf buf) {
            this(buf.readVarInt(), buf.readUnsignedByte());
        }

        public void encode(FriendlyByteBuf buf) {
            buf.writeVarInt(this.entityId);
            buf.writeByte(this.mask & 0x0F);
        }

        public void handle(Supplier<NetworkEvent.Context> supplier) {
            NetworkEvent.Context context = supplier.get();
            ServerPlayer player = context.getSender();
            if (player != null && player.level().getEntity(this.entityId)
                    instanceof com.antaurora.vettura.vehicle.PickupTruckEntity truck
                    && truck.isAlive()
                    && player.distanceToSqr(truck) <= 64.0 * 64.0) {
                for (int pane = 0; pane < 4; pane++) {
                    if ((this.mask & (1 << pane)) != 0) {
                        truck.damage().set("glass", pane, 0.0F);
                    }
                }
            }
            context.setPacketHandled(true);
        }
    }

    public record DriveMessage(int entityId, float throttle, float brake, float steer) {
        public DriveMessage(FriendlyByteBuf buf) {
            this(buf.readVarInt(), buf.readFloat(), buf.readFloat(), buf.readFloat());
        }

        public void encode(FriendlyByteBuf buf) {
            buf.writeVarInt(this.entityId);
            buf.writeFloat(this.throttle);
            buf.writeFloat(this.brake);
            buf.writeFloat(this.steer);
        }

        public void handle(Supplier<NetworkEvent.Context> supplier) {
            NetworkEvent.Context context = supplier.get();
            ServerPlayer player = context.getSender();
            if (player != null && player.level().getEntity(this.entityId) instanceof SoftBodyVehicleEntity truck
                    && player.getVehicle() == truck) {
                truck.acceptDrive(this.throttle, this.brake, this.steer);
            }
            context.setPacketHandled(true);
        }
    }

    /**
     * Quantized float field.  One short per component gives sub-millimetre
     * resolution over the useful ±2.5 m crash range while keeping a full
     * 2856-cell frame under 6 KB on the wire.
     */
    public record CollisionFieldMessage(UUID uuid, int version, float[] field) {
        private static final double FIELD_SCALE = 8192.0;

        public CollisionFieldMessage(FriendlyByteBuf buf) {
            this(new UUID(buf.readLong(), buf.readLong()), buf.readVarInt(),
                    readField(buf));
        }

        private static float[] readField(FriendlyByteBuf buf) {
            int length = buf.readVarInt();
            if (length < 0 || length > 16_384) {
                return new float[0];
            }
            float[] values = new float[length];
            for (int i = 0; i < length; i++) {
                values[i] = (float) (buf.readShort() / FIELD_SCALE);
            }
            return values;
        }

        public void encode(FriendlyByteBuf buf) {
            buf.writeLong(this.uuid.getMostSignificantBits());
            buf.writeLong(this.uuid.getLeastSignificantBits());
            buf.writeVarInt(this.version);
            buf.writeVarInt(this.field.length);
            for (float value : this.field) {
                double clamped = Math.max(-3.999, Math.min(3.999, value));
                buf.writeShort((int) Math.round(clamped * FIELD_SCALE));
            }
        }

        public void handle(Supplier<NetworkEvent.Context> supplier) {
            NetworkEvent.Context context = supplier.get();
            ServerPlayer player = context.getSender();
            if (player != null) {
                PickupTruckEntity target = null;
                for (PickupTruckEntity candidate : player.level().getEntitiesOfClass(
                        PickupTruckEntity.class, player.getBoundingBox().inflate(64.0),
                        candidate -> candidate.isAlive()
                                && candidate.getUUID().equals(this.uuid))) {
                    target = candidate;
                    break;
                }
                if (target != null) {
                    int expected = target.damage().frame().cell.length * 3;
                    boolean clear = this.field == null || this.field.length == 0;
                    boolean sized = this.field != null && this.field.length == expected;
                    boolean versioned = clear ? this.version == 0
                            : this.version >= 1_000_000;
                    // Only the player currently driving the truck may publish
                    // a non-empty crush field while it is occupied.  A nearby
                    // player used to be able to spoof any correctly-sized
                    // field for a truck they were not in; clearing is allowed
                    // from anyone nearby so a logout/removal can always
                    // release the server shadow.  An empty truck still accepts
                    // a nearby client's field because that client owns the
                    // only soft shell currently simulating it.
                    boolean driven = player.getVehicle() == target;
                    boolean emptyNear = target.getFirstPassenger() == null
                            && player.distanceToSqr(target) <= 24.0 * 24.0;
                    if ((clear || (sized && (driven || emptyNear))) && versioned
                            && (clear || expected > 0)) {
                        final PickupTruckEntity matched = target;
                        final float[] incoming = this.field == null ? new float[0] : this.field;
                        final int expectedLength = expected;
                        context.enqueueWork(() -> VnodoServerField.put(matched.getUUID(),
                                this.version, incoming, expectedLength));
                    }
                }
            }
            context.setPacketHandled(true);
        }
    }
}
