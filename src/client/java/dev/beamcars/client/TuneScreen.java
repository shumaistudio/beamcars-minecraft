package dev.beamcars.client;

import dev.beamcars.net.OpenTunePayload;
import dev.beamcars.net.TuneData;
import dev.beamcars.net.TunePayload;
import dev.beamcars.physics.VehicleDefs;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.minecraft.client.gui.components.Button;
import net.minecraft.client.gui.screens.Screen;
import net.minecraft.network.chat.Component;

/** レンチ調整画面: 各輪の車高/ばね/グリップ、エンジン載せ替え、リセット。ボタンのみで構成 (描画APIに依存しない)。 */
public class TuneScreen extends Screen {
    private final int entityId, defEngine;
    private final String vehicleId;
    private final TuneData d;
    private final Button[][] val = new Button[5][3];
    private Button engineBtn;
    private static final String[] NAMES = { "左前", "右前", "左後", "右後", "全輪" };

    public TuneScreen(OpenTunePayload p) {
        super(Component.literal("Tune"));
        this.entityId = p.entityId(); this.defEngine = p.defEngine(); this.vehicleId = p.vehicleId(); this.d = p.data().copy();
    }

    @Override
    public boolean isPauseScreen() { return false; }

    @Override
    protected void init() {
        int groupW = 130, labelW = 34;
        int rowW = labelW + 3 * groupW;
        int x0 = this.width / 2 - rowW / 2;
        int y = Math.max(6, this.height / 2 - 128);
        Button head = Button.builder(Component.literal("レンチ調整: " + vehicleId.toUpperCase()), b -> {}).bounds(x0, y, rowW, 20).build();
        head.active = false;
        addRenderableWidget(head);
        y += 24;
        for (int w = 0; w < 5; w++) {
            final int wi = w;
            Button lab = Button.builder(Component.literal(NAMES[w]), b -> {}).bounds(x0, y, labelW - 2, 20).build();
            lab.active = false;
            addRenderableWidget(lab);
            for (int k = 0; k < 3; k++) {
                final int ki = k;
                int gx = x0 + labelW + k * groupW;
                addRenderableWidget(Button.builder(Component.literal("-"), b -> change(wi, ki, -1)).bounds(gx, y, 18, 20).build());
                Button v = Button.builder(Component.literal(""), b -> {}).bounds(gx + 18, y, groupW - 40, 20).build();
                v.active = false;
                val[w][k] = v;
                addRenderableWidget(v);
                addRenderableWidget(Button.builder(Component.literal("+"), b -> change(wi, ki, +1)).bounds(gx + groupW - 22, y, 18, 20).build());
            }
            y += 22;
        }
        y += 6;
        addRenderableWidget(Button.builder(Component.literal("<"), b -> swapEngine(-1)).bounds(x0, y, 24, 20).build());
        engineBtn = Button.builder(Component.literal(""), b -> {}).bounds(x0 + 24, y, rowW - 48, 20).build();
        engineBtn.active = false;
        addRenderableWidget(engineBtn);
        addRenderableWidget(Button.builder(Component.literal(">"), b -> swapEngine(+1)).bounds(x0 + rowW - 24, y, 24, 20).build());
        y += 26;
        addRenderableWidget(Button.builder(Component.literal("設定をリセット"), b -> { d.reset(defEngine); refresh(); send(); }).bounds(x0, y, rowW / 2 - 2, 20).build());
        addRenderableWidget(Button.builder(Component.literal("閉じる"), b -> onClose()).bounds(x0 + rowW / 2 + 2, y, rowW / 2 - 2, 20).build());
        refresh();
    }

    private void change(int w, int k, int dir) {
        float step = k == 0 ? 1 : (k == 1 ? 10 : 5);
        for (int i = 0; i < 4; i++) {
            if (w != 4 && i != w) continue;
            if (k == 0) d.h[i] += dir * step; else if (k == 1) d.s[i] += dir * step; else d.g[i] += dir * step;
        }
        d.clamp();
        refresh();
        send();
    }

    private void swapEngine(int dir) {
        int n = VehicleDefs.ENGINES.length;
        d.engine = ((d.engine + dir) % n + n) % n;
        refresh();
        send();
    }

    private void refresh() {
        for (int w = 0; w < 5; w++) {
            int i = w == 4 ? 0 : w;
            val[w][0].setMessage(Component.literal(String.format("車高 %+dcm", (int) d.h[i])));
            val[w][1].setMessage(Component.literal(String.format("ばね %d%%", (int) d.s[i])));
            val[w][2].setMessage(Component.literal(String.format("グリップ %d%%", (int) d.g[i])));
        }
        engineBtn.setMessage(Component.literal("エンジン: " + VehicleDefs.ENGINES[d.engine].name + (d.engine == defEngine ? " (標準)" : "")));
    }

    private void send() {
        ClientPlayNetworking.send(new TunePayload(entityId, d.copy()));
    }
}
