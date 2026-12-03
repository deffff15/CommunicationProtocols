`timescale 1ns/1ps

// ---------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------
package can_tb_pkg;
    localparam int CLKS_PER_BIT = 100;
    localparam int FRAME_BITS   = 36;
    localparam int EVAL_AGE     = 38 * CLKS_PER_BIT;
    localparam int SPACING      = 40 * CLKS_PER_BIT;
endpackage

import can_tb_pkg::*;

// ---------------------------------------------------------------------------
// Interface
// ---------------------------------------------------------------------------
interface can_if (input logic clk, input wire can_a, input wire can_b, input wire bus);
    logic        rst_n;
    logic        start_a;
    logic [10:0] id_a;
    logic [7:0]  data_a;
    logic        start_b;
    logic [10:0] id_b;
    logic [7:0]  data_b;
    logic        busy_a;
    logic        done_a;
    logic        arb_a;
    logic [10:0] rxid_a;
    logic [7:0]  rxdata_a;
    logic        rxv_a;
    logic        busy_b;
    logic        done_b;
    logic        arb_b;
    logic [10:0] rxid_b;
    logic [7:0]  rxdata_b;
    logic        rxv_b;

    clocking mon_cb @(posedge clk);
        default input #1step;
        input rst_n, start_a, id_a, data_a, start_b, id_b, data_b;
        input busy_a, done_a, arb_a, rxid_a, rxdata_a, rxv_a;
        input busy_b, done_b, arb_b, rxid_b, rxdata_b, rxv_b;
        input bus;
    endclocking
endinterface


// ---------------------------------------------------------------------------
// Transaction
// ---------------------------------------------------------------------------
class CanTxn;
    bit        rst_n;
    bit        start [2];
    bit [10:0] id    [2];
    bit [7:0]  data  [2];

    rand bit [2:0]  kind;
    rand bit [10:0] ida;
    rand bit [10:0] idb;
    rand bit [7:0]  da;
    rand bit [7:0]  db;
    rand bit        b_first;
    rand int        arb_skew;
    rand int        late_skew;
    rand int        reset_at;

    int single_w = 20;
    int arb_w    = 40;
    int late_w   = 15;
    int rst_w    = 10;

    logic        busy    [2];
    logic        done    [2];
    logic        arb     [2];
    logic [10:0] rx_id   [2];
    logic [7:0]  rx_data [2];
    logic        rx_valid [2];
    logic        bus;

    constraint c_op {
        kind dist {3'd0 := single_w, 3'd1 := single_w, 3'd2 := arb_w, 3'd3 := late_w, 3'd4 := rst_w};
        ida != idb;
        arb_skew  inside {[0 : 1]};
        late_skew inside {[2 : 3000]};
        reset_at  inside {[1 : 3400]};
    }
endclass


// ---------------------------------------------------------------------------
// Scoreboard
// ---------------------------------------------------------------------------
class CanScoreboard;
    bit          chk        [2];
    bit [10:0]   cand_id    [2];
    bit [7:0]    cand_data  [2];
    bit          tx_pend    [2];
    bit [10:0]   tx_id      [2];
    bit [7:0]    tx_data    [2];
    int          acc_age    [2];
    int          busy_len   [2];
    int          busy_final [2];
    bit          busy_done  [2];
    bit          part       [2];
    int          arb_cnt    [2];
    int          arb_age    [2];
    int          done_cnt   [2];
    int          rxv_cnt    [2];
    logic [10:0] rxv_id     [2];
    logic [7:0]  rxv_data   [2];

    bit          frame_active;
    int          age;
    bit          prev_bus;

    int checked          = 0;
    int errors           = 0;
    int accepted_txns    = 0;
    int lost_start       = 0;
    int start_ignored    = 0;
    int single_frames    = 0;
    int frames_ab        = 0;
    int frames_ba        = 0;
    int arb_frames       = 0;
    int equal_id_frames  = 0;
    int no_tx_frames     = 0;
    int rx_ok            = 0;
    int done_ok          = 0;
    int arb_ok           = 0;
    int busy_off_nom     = 0;
    int busy_len_seen    = 0;
    int resets_mid_frame = 0;
    int resets_idle      = 0;
    int arb_pos  [11];
    int id_one   [11];
    int id_zero  [11];
    int data_one [8];
    int data_zero [8];

    function new();
        for (int i = 0; i < 11; i++) begin
            arb_pos[i] = 0;
            id_one[i]  = 0;
            id_zero[i] = 0;
        end
        for (int i = 0; i < 8; i++) begin
            data_one[i]  = 0;
            data_zero[i] = 0;
        end
        reset_model();
        prev_bus = 1'b1;
    endfunction

    function void reset_frame();
        for (int i = 0; i < 2; i++) begin
            part[i]       = 1'b0;
            arb_cnt[i]    = 0;
            arb_age[i]    = 0;
            done_cnt[i]   = 0;
            rxv_cnt[i]    = 0;
            busy_done[i]  = 1'b0;
            busy_final[i] = 0;
        end
    endfunction

    function void reset_model();
        for (int i = 0; i < 2; i++) begin
            chk[i]      = 1'b0;
            tx_pend[i]  = 1'b0;
            acc_age[i]  = 0;
            busy_len[i] = 0;
        end
        frame_active = 1'b0;
        age          = 0;
        reset_frame();
    endfunction

    function string nm(int i);
        return (i == 0) ? "A" : "B";
    endfunction

    function void accepted(int i);
        tx_pend[i]  = 1'b1;
        tx_id[i]    = cand_id[i];
        tx_data[i]  = cand_data[i];
        acc_age[i]  = 0;
        busy_len[i] = 1;
        busy_done[i] = 1'b0;
        accepted_txns++;

        for (int b = 0; b < 11; b++) begin
            if (cand_id[i][b]) id_one[b]++;
            else               id_zero[b]++;
        end
        for (int b = 0; b < 8; b++) begin
            if (cand_data[i][b]) data_one[b]++;
            else                 data_zero[b]++;
        end

        if (frame_active && age <= 2)
            part[i] = 1'b1;
    endfunction

    function bit check_busy(int n);
        bit ok = 1;
        int diff;

        if (!busy_done[n]) begin
            $error("[SB] node %s: busy_o did not fall within the frame window @ %0t", nm(n), $time);
            ok = 0;
        end
        else begin
            busy_len_seen = busy_final[n];
            diff = busy_final[n] - FRAME_BITS * CLKS_PER_BIT;
            if (diff < 0) diff = -diff;
            if (diff > CLKS_PER_BIT) begin
                $error("[SB] node %s: busy length mismatch @ %0t: got %0d cycles, expected about %0d",
                       nm(n), $time, busy_final[n], FRAME_BITS * CLKS_PER_BIT);
                ok = 0;
            end
            else if (busy_final[n] != FRAME_BITS * CLKS_PER_BIT)
                busy_off_nom++;
        end

        return ok;
    endfunction

    function bit check_receiver(int tx, int rx);
        bit ok = 1;

        if (rxv_cnt[rx] != 1) begin
            $error("[SB] node %s: rx_valid_o pulses mismatch @ %0t: got %0d, expected 1 (id %h, data %h from node %s)",
                   nm(rx), $time, rxv_cnt[rx], tx_id[tx], tx_data[tx], nm(tx));
            ok = 0;
        end
        else if (rxv_id[rx] !== tx_id[tx] || rxv_data[rx] !== tx_data[tx]) begin
            $error("[SB] node %s: received id/data mismatch @ %0t: got %h/%h, expected %h/%h",
                   nm(rx), $time, rxv_id[rx], rxv_data[rx], tx_id[tx], tx_data[tx]);
            ok = 0;
        end
        else
            rx_ok++;

        if (rxv_cnt[tx] != 0) begin
            $error("[SB] node %s: rx_valid_o asserted for its own frame @ %0t", nm(tx), $time);
            ok = 0;
        end

        return ok;
    endfunction

    function bit check_done(int tx, int other);
        bit ok = 1;

        if (done_cnt[tx] != 1) begin
            $error("[SB] node %s: tx_done_o pulses mismatch @ %0t: got %0d, expected 1",
                   nm(tx), $time, done_cnt[tx]);
            ok = 0;
        end
        else
            done_ok++;

        if (done_cnt[other] != 0) begin
            $error("[SB] node %s: tx_done_o asserted without a transmission @ %0t", nm(other), $time);
            ok = 0;
        end

        return ok;
    endfunction

    function bit evaluate_frame();
        bit        ok = 1;
        int        np;
        int        x;
        int        y;
        int        w;
        int        l;
        int        h;
        int        p;
        bit [10:0] dif;

        np = int'(part[0]) + int'(part[1]);

        if (np == 0) begin
            no_tx_frames++;
            $error("[SB] bus activity without a transmitter @ %0t", $time);
            ok = 0;
        end
        else if (np == 1) begin
            x = part[0] ? 0 : 1;
            y = 1 - x;
            single_frames++;
            if (x == 0) frames_ab++;
            else        frames_ba++;

            if (arb_cnt[x] != 0 || arb_cnt[y] != 0) begin
                $error("[SB] arb_lost_o asserted in a frame without a competitor @ %0t", $time);
                ok = 0;
            end
            if (!check_receiver(x, y)) ok = 0;
            if (!check_done(x, y))     ok = 0;
            if (!check_busy(x))        ok = 0;
        end
        else begin
            if (tx_id[0] == tx_id[1])
                equal_id_frames++;
            else begin
                arb_frames++;
                w = (tx_id[0] < tx_id[1]) ? 0 : 1;
                l = 1 - w;

                dif = tx_id[0] ^ tx_id[1];
                h   = 10;
                while (h > 0 && !dif[h]) h--;
                p = 11 - h;

                if (arb_cnt[l] != 1) begin
                    $error("[SB] node %s: arb_lost_o pulses mismatch @ %0t: got %0d, expected 1 (ids %h / %h)",
                           nm(l), $time, arb_cnt[l], tx_id[0], tx_id[1]);
                    ok = 0;
                end
                else if (arb_age[l] < CLKS_PER_BIT * p + 70 || arb_age[l] > CLKS_PER_BIT * p + 92) begin
                    $error("[SB] node %s: arb_lost_o at the wrong time @ %0t: cycle %0d, expected about %0d (first differing id bit %0d)",
                           nm(l), $time, arb_age[l], CLKS_PER_BIT * p + 75, h);
                    ok = 0;
                end
                else begin
                    arb_ok++;
                    arb_pos[p - 1]++;
                end

                if (arb_cnt[w] != 0) begin
                    $error("[SB] node %s: arb_lost_o asserted for the winner @ %0t", nm(w), $time);
                    ok = 0;
                end
                if (!check_receiver(w, l)) ok = 0;
                if (!check_done(w, l))     ok = 0;
                if (!check_busy(w))        ok = 0;
            end
        end

        return ok;
    endfunction

    function void check(CanTxn tr);
        bit ok = 1;

        if (!tr.rst_n) begin
            if (frame_active) resets_mid_frame++;
            else              resets_idle++;

            if (tr.bus !== 1'b1) begin
                $error("[SB] bus not recessive during reset @ %0t", $time);
                ok = 0;
            end

            reset_model();
        end
        else begin
            if (frame_active) age++;

            for (int i = 0; i < 2; i++) begin
                if (tr.arb[i] === 1'b1) begin
                    if (!frame_active) begin
                        $error("[SB] node %s: unexpected arb_lost_o @ %0t", nm(i), $time);
                        ok = 0;
                    end
                    else begin
                        arb_cnt[i]++;
                        if (arb_cnt[i] == 1) arb_age[i] = age;
                    end
                end

                if (tr.done[i] === 1'b1) begin
                    if (!frame_active) begin
                        $error("[SB] node %s: unexpected tx_done_o @ %0t", nm(i), $time);
                        ok = 0;
                    end
                    else
                        done_cnt[i]++;
                end

                if (tr.rx_valid[i] === 1'b1) begin
                    if (!frame_active) begin
                        $error("[SB] node %s: unexpected rx_valid_o @ %0t", nm(i), $time);
                        ok = 0;
                    end
                    else begin
                        rxv_cnt[i]++;
                        rxv_id[i]   = tr.rx_id[i];
                        rxv_data[i] = tr.rx_data[i];
                    end
                end
            end

            for (int i = 0; i < 2; i++) begin
                if (tx_pend[i]) begin
                    acc_age[i]++;
                    if (tr.busy[i] === 1'b1)
                        busy_len[i]++;
                    else begin
                        busy_final[i] = busy_len[i];
                        busy_done[i]  = 1'b1;
                        tx_pend[i]    = 1'b0;
                    end
                end
            end

            for (int i = 0; i < 2; i++) begin
                if (chk[i]) begin
                    chk[i] = 1'b0;
                    if (tr.busy[i] === 1'b1)
                        accepted(i);
                    else
                        lost_start++;
                end

                if (tr.start[i] === 1'b1 && tr.busy[i] === 1'b1)
                    start_ignored++;

                if (tr.start[i] === 1'b1 && tr.busy[i] !== 1'b1) begin
                    chk[i]       = 1'b1;
                    cand_id[i]   = tr.id[i];
                    cand_data[i] = tr.data[i];
                end
            end

            if (!frame_active && prev_bus === 1'b1 && tr.bus === 1'b0) begin
                frame_active = 1'b1;
                age          = 0;
                reset_frame();
                for (int i = 0; i < 2; i++)
                    if (tx_pend[i] && acc_age[i] <= 2)
                        part[i] = 1'b1;
            end

            if (frame_active && age == EVAL_AGE) begin
                if (!evaluate_frame()) ok = 0;
                frame_active = 1'b0;
            end
        end

        prev_bus = tr.bus;

        checked++;
        if (!ok) errors++;
    endfunction

    function void report();
        $display("---------------- scoreboard ----------------");
        $display("cycles checked          : %0d", checked);
        $display("errors                  : %0d", errors);
        $display("transmissions accepted  : %0d", accepted_txns);
        $display("start_i lost (not idle) : %0d", lost_start);
        $display("start_i ignored (busy)  : %0d", start_ignored);
        $display("single frames           : %0d", single_frames);
        $display("  node A -> node B      : %0d", frames_ab);
        $display("  node B -> node A      : %0d", frames_ba);
        $display("arbitration frames      : %0d", arb_frames);
        $display("frames with equal ids   : %0d", equal_id_frames);
        $display("frames without sender   : %0d", no_tx_frames);
        $display("frames received correctly   : %0d", rx_ok);
        $display("tx_done_o correct           : %0d", done_ok);
        $display("arb_lost_o correct          : %0d", arb_ok);
        $display("busy != 36 bit times    : %0d (last %0d, nominal %0d)",
                 busy_off_nom, busy_len_seen, FRAME_BITS * CLKS_PER_BIT);
        $display("resets mid-frame        : %0d", resets_mid_frame);
        $display("resets while idle       : %0d", resets_idle);
        for (int i = 0; i < 11; i++)
            $display("arbitration decided at id bit %0d: %0d", 10 - i, arb_pos[i]);
        for (int i = 0; i < 11; i++)
            $display("id bit %0d sent: ones %0d, zeros %0d", i, id_one[i], id_zero[i]);
        for (int i = 0; i < 8; i++)
            $display("data bit %0d sent: ones %0d, zeros %0d", i, data_one[i], data_zero[i]);
        $display("--------------------------------------------");

        if (frames_ab == 0 || frames_ba == 0)
            $warning("[SB] a single frame was not sent in both directions");
        if (rx_ok == 0)
            $warning("[SB] no frame was received correctly");
        if (done_ok == 0)
            $warning("[SB] tx_done_o was never asserted correctly");
        if (arb_frames == 0 || arb_ok == 0)
            $warning("[SB] no arbitration was resolved correctly");
        for (int i = 0; i < 11; i++)
            if (arb_pos[i] == 0)
                $warning("[SB] arbitration was never decided at id bit %0d", 10 - i);
        for (int i = 0; i < 11; i++)
            if (id_one[i] == 0 || id_zero[i] == 0)
                $warning("[SB] id bit %0d was not sent as both 0 and 1", i);
        for (int i = 0; i < 8; i++)
            if (data_one[i] == 0 || data_zero[i] == 0)
                $warning("[SB] data bit %0d was not sent as both 0 and 1", i);
        if (lost_start == 0)
            $warning("[SB] tx_start_i while the node was not idle was never applied");
        if (start_ignored == 0)
            $warning("[SB] tx_start_i while busy was never applied");
        if (resets_mid_frame == 0)
            $warning("[SB] reset was never applied in the middle of a frame");
        if (resets_idle == 0)
            $warning("[SB] reset was never applied while idle");
        if (busy_off_nom != 0)
            $warning("[SB] tx_busy_o lasted %0d cycles instead of %0d (36 bit times) in %0d transmissions",
                     busy_len_seen, FRAME_BITS * CLKS_PER_BIT, busy_off_nom);
    endfunction
endclass


// ---------------------------------------------------------------------------
// Monitor
// ---------------------------------------------------------------------------
class CanMonitor;
    virtual can_if  vif;
    CanScoreboard   sb;

    function new(virtual can_if vif, CanScoreboard sb);
        this.vif = vif;
        this.sb  = sb;
    endfunction

    task run();
        CanTxn tr;
        forever begin
            @(vif.mon_cb);
            tr = new();
            tr.rst_n       = vif.mon_cb.rst_n;
            tr.start[0]    = vif.mon_cb.start_a;
            tr.id[0]       = vif.mon_cb.id_a;
            tr.data[0]     = vif.mon_cb.data_a;
            tr.start[1]    = vif.mon_cb.start_b;
            tr.id[1]       = vif.mon_cb.id_b;
            tr.data[1]     = vif.mon_cb.data_b;
            tr.busy[0]     = vif.mon_cb.busy_a;
            tr.done[0]     = vif.mon_cb.done_a;
            tr.arb[0]      = vif.mon_cb.arb_a;
            tr.rx_id[0]    = vif.mon_cb.rxid_a;
            tr.rx_data[0]  = vif.mon_cb.rxdata_a;
            tr.rx_valid[0] = vif.mon_cb.rxv_a;
            tr.busy[1]     = vif.mon_cb.busy_b;
            tr.done[1]     = vif.mon_cb.done_b;
            tr.arb[1]      = vif.mon_cb.arb_b;
            tr.rx_id[1]    = vif.mon_cb.rxid_b;
            tr.rx_data[1]  = vif.mon_cb.rxdata_b;
            tr.rx_valid[1] = vif.mon_cb.rxv_b;
            tr.bus         = vif.mon_cb.bus;
            sb.check(tr);
        end
    endtask
endclass


// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------
class CanDriver;
    virtual can_if vif;

    function new(virtual can_if vif);
        this.vif = vif;
    endfunction

    task drive(CanTxn tr);
        @(negedge vif.clk);
        vif.rst_n   <= tr.rst_n;
        vif.start_a <= tr.start[0];
        vif.id_a    <= tr.id[0];
        vif.data_a  <= tr.data[0];
        vif.start_b <= tr.start[1];
        vif.id_b    <= tr.id[1];
        vif.data_b  <= tr.data[1];
    endtask
endclass


// ---------------------------------------------------------------------------
// Generator
// ---------------------------------------------------------------------------
class CanGenerator;
    CanDriver drv;
    int       num_random;

    bit [10:0] lia = 11'h000;
    bit [7:0]  lda = 8'h00;
    bit [10:0] lib = 11'h000;
    bit [7:0]  ldb = 8'h00;

    function new(CanDriver drv, int num_random);
        this.drv        = drv;
        this.num_random = num_random;
    endfunction

    task step(bit rst_n, bit sa, bit [10:0] ia, bit [7:0] da,
              bit sb, bit [10:0] ib, bit [7:0] db);
        CanTxn tr;
        tr          = new();
        tr.rst_n    = rst_n;
        tr.start[0] = sa;
        tr.id[0]    = ia;
        tr.data[0]  = da;
        tr.start[1] = sb;
        tr.id[1]    = ib;
        tr.data[1]  = db;
        lia = ia;
        lda = da;
        lib = ib;
        ldb = db;
        drv.drive(tr);
    endtask

    task calm(int n = 1);
        repeat (n) step(1'b1, 1'b0, lia, lda, 1'b0, lib, ldb);
    endtask

    task frame_a(bit [10:0] id, bit [7:0] d);
        step(1'b1, 1'b1, id, d, 1'b0, lib, ldb);
        calm(SPACING);
    endtask

    task frame_b(bit [10:0] id, bit [7:0] d);
        step(1'b1, 1'b0, lia, lda, 1'b1, id, d);
        calm(SPACING);
    endtask

    task frames(bit [10:0] ia, bit [7:0] da, bit [10:0] ib, bit [7:0] db,
                int skew, bit b_first);
        if (skew == 0)
            step(1'b1, 1'b1, ia, da, 1'b1, ib, db);
        else if (!b_first) begin
            step(1'b1, 1'b1, ia, da, 1'b0, ib, db);
            calm(skew - 1);
            step(1'b1, 1'b0, ia, da, 1'b1, ib, db);
        end
        else begin
            step(1'b1, 1'b0, ia, da, 1'b1, ib, db);
            calm(skew - 1);
            step(1'b1, 1'b1, ia, da, 1'b0, ib, db);
        end
        calm(SPACING);
    endtask

    task reset_in_frame(int pt);
        step(1'b1, 1'b1, 11'h155, 8'h55, 1'b0, lib, ldb);
        calm(pt);
        step(1'b0, 1'b0, 11'h155, 8'h55, 1'b0, lib, ldb);
        calm(30);
        frame_a(11'h155, 8'h55);
    endtask

    task directed();
        bit [10:0] id;
        bit [7:0]  d;
        bit [10:0] hi;
        bit [10:0] lo;
        bit [10:0] win;
        bit [10:0] lose;
        int        hs   [3] = '{10, 5, 0};
        int        late [5] = '{2, 5, 50, 1000, 3000};
        int        pts  [5] = '{50, 1000, 2650, 2790, 3200};

        step(1'b0, 1'b0, 11'h000, 8'h00, 1'b0, 11'h000, 8'h00);
        step(1'b0, 1'b0, 11'h000, 8'h00, 1'b0, 11'h000, 8'h00);
        step(1'b1, 1'b0, 11'h000, 8'h00, 1'b0, 11'h000, 8'h00);
        calm(20);

        frame_a(11'h000, 8'h00);
        frame_a(11'h7FF, 8'hFF);
        frame_a(11'h123, 8'hA5);
        frame_a(11'h555, 8'h5A);
        frame_a(11'h2AA, 8'hFF);
        frame_a(11'h001, 8'h01);
        for (int b = 0; b < 11; b++) begin
            id = 11'd1 << b;
            frame_a(id, 8'h3C);
        end
        for (int b = 0; b < 8; b++) begin
            d = 8'd1 << b;
            frame_a(11'h2A5, d);
            d = ~d;
            frame_a(11'h2A5, d);
        end

        frame_b(11'h000, 8'h00);
        frame_b(11'h7FF, 8'hFF);
        frame_b(11'h456, 8'h5A);
        frame_b(11'h2AA, 8'hA5);
        frame_b(11'h0F0, 8'hC3);
        frame_b(11'h70F, 8'h3C);

        for (int h = 0; h < 11; h++) begin
            hi   = (11'h2AA >> (h + 1)) << (h + 1);
            lo   = 11'h155 & ((11'd1 << h) - 11'd1);
            win  = hi | lo;
            lose = hi | (11'd1 << h) | lo;
            frames(win,  8'hA5, lose, 8'h5A, 0, 1'b0);
            frames(lose, 8'h5A, win,  8'hA5, 0, 1'b0);
        end

        foreach (hs[i]) begin
            hi   = (11'h2AA >> (hs[i] + 1)) << (hs[i] + 1);
            lo   = 11'h155 & ((11'd1 << hs[i]) - 11'd1);
            win  = hi | lo;
            lose = hi | (11'd1 << hs[i]) | lo;
            frames(win,  8'hA5, lose, 8'h5A, 1, 1'b0);
            frames(lose, 8'h5A, win,  8'hA5, 1, 1'b0);
        end

        foreach (late[i]) begin
            frames(11'h111, 8'h11, 11'h222, 8'h22, late[i], 1'b0);
            frames(11'h333, 8'h33, 11'h444, 8'h44, late[i], 1'b1);
        end

        step(1'b1, 1'b1, 11'h0F0, 8'h0F, 1'b0, lib, ldb);
        calm(500);
        step(1'b1, 1'b1, 11'h0F1, 8'hF0, 1'b0, lib, ldb);
        calm(SPACING);

        foreach (pts[i])
            reset_in_frame(pts[i]);

        step(1'b1, 1'b1, 11'h100, 8'h01, 1'b1, 11'h200, 8'h02);
        calm(300);
        step(1'b0, 1'b0, 11'h100, 8'h01, 1'b0, 11'h200, 8'h02);
        calm(30);
        frame_a(11'h155, 8'h55);

        step(1'b0, 1'b0, lia, lda, 1'b0, lib, ldb);
        calm(5);
        frame_b(11'h2D2, 8'h96);
    endtask

    task random_run();
        CanTxn tr;

        repeat (num_random) begin
            tr = new();
            if (!tr.randomize())
                $fatal(1, "[GEN] randomization failed");

            case (tr.kind)
                0: begin
                    frame_a(tr.ida, tr.da);
                end
                1: begin
                    frame_b(tr.idb, tr.db);
                end
                2: begin
                    frames(tr.ida, tr.da, tr.idb, tr.db, tr.arb_skew, tr.b_first);
                end
                3: begin
                    frames(tr.ida, tr.da, tr.idb, tr.db, tr.late_skew, tr.b_first);
                end
                default: begin
                    step(1'b1, 1'b1, tr.ida, tr.da, 1'b0, lib, ldb);
                    calm(tr.reset_at);
                    step(1'b0, 1'b0, tr.ida, tr.da, 1'b0, lib, ldb);
                    calm(30);
                end
            endcase
        end
    endtask
endclass


// ---------------------------------------------------------------------------
// Environment
// ---------------------------------------------------------------------------
class CanEnvironment;
    CanGenerator  gen;
    CanDriver     drv;
    CanMonitor    mon;
    CanScoreboard sb;

    virtual can_if vif;

    function new(virtual can_if vif, int num_random = 30);
        this.vif = vif;
        sb  = new();
        drv = new(vif);
        mon = new(vif, sb);
        gen = new(drv, num_random);
    endfunction

    task run();
        fork
            mon.run();
        join_none

        gen.directed();
        gen.random_run();

        repeat (2) @(posedge vif.clk);
        #1;
        sb.report();

        if (sb.errors != 0)
            $fatal(1, "[ENV] TEST FAILED (%0d errors)", sb.errors);
        else
            $display("[ENV] TEST PASSED");
    endtask
endclass


// ---------------------------------------------------------------------------
// Top
// ---------------------------------------------------------------------------
module tb_can_simplified;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    wire can_a_w;
    wire can_b_w;
    wire bus_w;

    assign bus_w = can_a_w & can_b_w;

    can_if vif (clk, can_a_w, can_b_w, bus_w);

    can_simplified #(.CLKS_PER_BIT(CLKS_PER_BIT)) dut_a (
        .clk        (clk),
        .rst_n      (vif.rst_n),
        .tx_start_i (vif.start_a),
        .tx_id_i    (vif.id_a),
        .tx_data_i  (vif.data_a),
        .tx_busy_o  (vif.busy_a),
        .tx_done_o  (vif.done_a),
        .arb_lost_o (vif.arb_a),
        .rx_id_o    (vif.rxid_a),
        .rx_data_o  (vif.rxdata_a),
        .rx_valid_o (vif.rxv_a),
        .can_tx_o   (can_a_w),
        .can_rx_i   (bus_w)
    );

    can_simplified #(.CLKS_PER_BIT(CLKS_PER_BIT)) dut_b (
        .clk        (clk),
        .rst_n      (vif.rst_n),
        .tx_start_i (vif.start_b),
        .tx_id_i    (vif.id_b),
        .tx_data_i  (vif.data_b),
        .tx_busy_o  (vif.busy_b),
        .tx_done_o  (vif.done_b),
        .arb_lost_o (vif.arb_b),
        .rx_id_o    (vif.rxid_b),
        .rx_data_o  (vif.rxdata_b),
        .rx_valid_o (vif.rxv_b),
        .can_tx_o   (can_b_w),
        .can_rx_i   (bus_w)
    );

    CanEnvironment env;

    initial begin
        $dumpfile("can_simplified_waveform.vcd");
        $dumpvars(0, tb_can_simplified);
        #5us;
        $dumpoff;
    end

    initial begin
        vif.rst_n   = 1'b0;
        vif.start_a = 1'b0;
        vif.id_a    = 11'h000;
        vif.data_a  = 8'h00;
        vif.start_b = 1'b0;
        vif.id_b    = 11'h000;
        vif.data_b  = 8'h00;

        repeat (2) @(negedge clk);

        env = new(vif);
        env.run();
        $finish;
    end

    initial begin
        #50ms;
        $fatal(1, "[TB] timeout");
    end
endmodule //The last line must be empty so vscode doesn't give a mistake

