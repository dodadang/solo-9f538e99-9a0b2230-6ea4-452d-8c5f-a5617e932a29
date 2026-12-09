//==============================================================================
// adc_sample_ctrl.v
//
// Two-channel sampling controller for a battery test bench that shares one
// 12-bit ADC between a voltage channel (ch0) and a current channel (ch1).
//
//   - Single clock, synchronous active-high reset.
//   - Each channel requests samples through an independent ready/valid
//     request stream (req_valid[c] / req_ready[c]).
//   - The ADC performs one conversion at a time and its result may be
//     delayed arbitrarily (adc_start -> adc_valid latency).
//   - The first conversion after reset's first strobe is discarded, and so
//     is the first conversion after every channel selection switch; back to
//     back conversions on the SAME channel are never discarded.
//   - Every accepted request produces exactly one delivered reading, in
//     per-channel acceptance order.
//   - A completed reading is presented on a shared ready/valid output port;
//     rd_data / rd_ch / rd_valid stay stable until the rd_ready handshake.
//   - While one channel waits for its next sample the other channel can
//     deliver at most two samples (the required fairness bound).
//
// Performance architecture (optimized versus a serial IDLE->...->OUT FSM):
//
//   1. PACKED CONVERSION ENGINE.  The engine is either IDLE or BUSY.  When a
//      conversion result returns (adc_valid) the next queued request is
//      started ON THE SAME CYCLE (adc_start strobe), so the ADC has no idle
//      bubble between two conversions.  A discard conversion is immediately
//      followed by the real conversion of the same channel.
//   2. PER-CHANNEL RESULT FIFOs.  Real conversion results are pushed into a
//      small per-channel FIFO instead of parking the whole pipeline; while
//      the reader stalls, the ADC keeps converting accepted requests, so the
//      reader never serializes the conversion engine.
//   3. STICKY SCHEDULING.  While the currently selected channel still has
//      pending requests (and FIFO room) the engine keeps servicing it, so a
//      burst of same-channel requests costs one discard only (the first
//      strobe / channel switch) instead of one discard per round-robin turn.
//   4. FAIRNESS-BOUNDED OUTPUT ARBITER.  Deliveries are popped from the
//      result FIFOs through an independent output register.  A channel is
//      allowed at most two consecutive deliveries while the other channel
//      still holds an accepted-but-undelivered request; round-robin is used
//      as the tie break.  This bounds "other channel deliveries inside a
//      request-to-delivery interval" to two without ever deadlocking.
//
// Fully synchronous single clocked always block for every state register plus
// two purely combinational blocks (scheduler pick / output arbitration) with
// complete default assignments, so synthesis infers no latches.
//==============================================================================

module adc_sample_ctrl #(
    parameter integer DATA_W = 12,   // ADC sample width
    // Per-channel result/request depth.  The scheduler pending lead cap (two)
    // plus the output run limiter keep the in-flight backlog small, so a depth
    // of four is sufficient while staying well inside the cell-area budget.
    parameter integer Q_DEPTH = 4
) (
    input  wire              clk,
    input  wire              rst,        // synchronous reset, active high

    // Per-channel request interface (valid/ready), bit [0] = voltage ch0,
    // bit [1] = current ch1.  A request is accepted on the cycle
    // req_valid[c] && req_ready[c].
    input  wire [1:0]        req_valid,
    output wire [1:0]        req_ready,

    // Shared read/delivery interface (valid/ready).  Payload and channel id
    // are held stable until the handshake.
    output reg  [DATA_W-1:0] rd_data,
    output reg               rd_ch,      // 0 = ch0, 1 = ch1
    output reg               rd_valid,
    input  wire              rd_ready,

    // ADC side: start strobe + mux channel select, delayed result.
    output reg               adc_start,
    output reg               adc_ch,     // 0 = ch0, 1 = ch1
    input  wire [DATA_W-1:0] adc_data,
    input  wire              adc_valid,

    // Observation/status ports (used by testbenches and checks).
    output reg  [15:0]       discard_count,  // discarded conversion results
    output reg  [15:0]       deliver_count,  // completed read handshakes
    output reg  [2:0]        fsm_state       // see localparam encoding below
);

    // Observation state encoding (kept stable for external monitors):
    localparam [2:0] S_IDLE      = 3'd0; // engine idle, no reading held
    localparam [2:0] S_WAIT_DISC = 3'd1; // discard conversion in progress
    localparam [2:0] S_WAIT_CONV = 3'd2; // real conversion in progress
    localparam [2:0] S_OUT       = 3'd3; // engine idle, a reading is held

    localparam integer QD = Q_DEPTH;
    // FIFO index / pointer width (extra bit distinguishes full from empty).
    localparam integer AW = (QD < 2) ? 1 : $clog2(QD);
    localparam integer PW = AW + 1;
    // Accounting counters only have to span the per-channel queue depth.
    localparam integer CW = PW;

    // Per-channel accepted/scheduled/delivered counters:
    //   acc[c]   = requests accepted on the request interface
    //   srv[c]   = requests consumed by the conversion scheduler
    //   deliv[c] = results handed over through the read interface
    // pending (accepted, not yet scheduled) = acc - srv
    reg [CW-1:0] acc0, acc1;
    reg [CW-1:0] srv0, srv1;
    reg [CW-1:0] deliv0, deliv1;

    // Per-channel result FIFOs.
    reg [DATA_W-1:0] mem0 [0:QD-1];
    reg [DATA_W-1:0] mem1 [0:QD-1];
    reg [PW-1:0]     wr0, rd0p, wr1, rd1p;

    // Conversion engine state.
    reg       cur_ch;         // channel of the conversion in flight
    reg       ever_started;   // at least one strobe since reset
    reg       last_start_ch;  // channel of the most recent ADC strobe

    // Output fairness: consecutive-delivery run tracker (run_ch/run_cnt) plus
    // a round-robin tie-break preference for selecting between two loadable
    // channels.  The run resets only when the other channel presents, so the
    // <=2 bound survives reader stalls and output bubbles.
    reg       run_ch;
    reg [1:0] run_cnt;
    reg       rr_ptr;

    //--------------------------------------------------------------------------
    // Combinational status wires.
    //--------------------------------------------------------------------------
    wire [CW-1:0] pend0 = acc0 - srv0;
    wire [CW-1:0] pend1 = acc1 - srv1;

    wire [PW-1:0] cnt0  = wr0 - rd0p;
    wire [PW-1:0] cnt1  = wr1 - rd1p;
    wire [PW-1:0] room0 = QD[PW-1:0] - cnt0;
    wire [PW-1:0] room1 = QD[PW-1:0] - cnt1;

    assign req_ready[0] = (pend0 < QD);
    assign req_ready[1] = (pend1 < QD);

    // The engine can launch a strobe when it is idle, or on the exact cycle a
    // real conversion result comes back (packed back-to-back scheduling).
    wire engine_can_launch =
        (fsm_state == S_IDLE) || (fsm_state == S_OUT) ||
        ((fsm_state == S_WAIT_CONV) && adc_valid);

    //--------------------------------------------------------------------------
    // Scheduler pick: sticky on the last selected channel so same-channel
    // bursts are served back to back without a discard, plus a pending lead
    // cap.  While the other channel still has UNSCHEDULED accepted requests,
    // a channel is not scheduled again once its pending lead reaches two, so
    // one channel cannot consume unbounded conversions while the other channel
    // still has queued work.  When the other channel has nothing pending, the
    // current channel is always allowed to drain its own backlog.  This keeps
    // every result FIFO drainable (no wedge) and bounds conversion lead; the
    // output arbiter below bounds the actual delivery order.  Complete
    // defaults keep this block latch-free.
    //--------------------------------------------------------------------------
    localparam integer FAIR_LIMIT = 2;
    wire pick0_fair = !((pend1 > {CW{1'b0}}) &&
                        ((pend0 - pend1) >= FAIR_LIMIT[CW-1:0]));
    wire pick1_fair = !((pend0 > {CW{1'b0}}) &&
                        ((pend1 - pend0) >= FAIR_LIMIT[CW-1:0]));

    reg pick_valid;
    reg pick_ch;
    always @(*) begin
        pick_valid = 1'b0;
        pick_ch    = 1'b0;
        if (engine_can_launch) begin
            if (last_start_ch == 1'b0) begin
                if ((pend0 > {CW{1'b0}}) && (room0 > {PW{1'b0}}) && pick0_fair) begin
                    pick_ch    = 1'b0;
                    pick_valid = 1'b1;
                end else if ((pend1 > {CW{1'b0}}) && (room1 > {PW{1'b0}}) && pick1_fair) begin
                    pick_ch    = 1'b1;
                    pick_valid = 1'b1;
                end
            end else begin
                if ((pend1 > {CW{1'b0}}) && (room1 > {PW{1'b0}}) && pick1_fair) begin
                    pick_ch    = 1'b1;
                    pick_valid = 1'b1;
                end else if ((pend0 > {CW{1'b0}}) && (room0 > {PW{1'b0}}) && pick0_fair) begin
                    pick_ch    = 1'b0;
                    pick_valid = 1'b1;
                end
            end
        end
    end

    // Discard rule on the next strobe: first strobe after reset, or switch.
    wire need_discard = (!ever_started) || (pick_ch != last_start_ch);

    //--------------------------------------------------------------------------
    // Output arbitration: pop a result FIFO into the shared output register.
    // A channel is blocked from presenting another reading when the guarded
    // other channel is still outstanding and has no fairness credit left.
    //--------------------------------------------------------------------------
    wire out_fire = rd_valid && rd_ready;
    wire slot_loadable = (!rd_valid) || out_fire;

    // Delivery fairness limiter driven by accepted-but-not-delivered counts.
    // Using counts rather than FIFO occupancy means a reading converted long
    // before the other channel requested is still bounded.
    wire [CW-1:0] out0 = acc0 - deliv0;
    wire [CW-1:0] out1 = acc1 - deliv1;

    // Consecutive-delivery run limiter.  A channel may present at most two
    // readings in a row while the other channel still has accepted-but-
    // undelivered work; the third attempt waits for the other channel to
    // deliver (or drain).  The run resets only when the OTHER channel
    // presents, so reader stalls and empty output bubbles do not relax the
    // bound.  A run belongs to one channel at a time, hence the two block
    // conditions cannot both be true, and the scheduler lead cap plus FIFO
    // depth guarantee the blocked channel's result appears: deadlock-free.
    wire c0_blocked = (run_ch == 1'b0) && (run_cnt == 2'd2) &&
                      (out1 > {CW{1'b0}});
    wire c1_blocked = (run_ch == 1'b1) && (run_cnt == 2'd2) &&
                      (out0 > {CW{1'b0}});
    wire c0_have = (cnt0 > {PW{1'b0}}) && !c0_blocked;
    wire c1_have = (cnt1 > {PW{1'b0}}) && !c1_blocked;

    reg       load_en;
    reg       load_sel;
    always @(*) begin
        load_en  = 1'b0;
        load_sel = 1'b0;
        if (slot_loadable && (c0_have || c1_have)) begin
            load_en = 1'b1;
            if (rr_ptr == 1'b0)
                load_sel = c0_have ? 1'b0 : 1'b1;
            else
                load_sel = c1_have ? 1'b1 : 1'b0;
        end
    end

    //--------------------------------------------------------------------------
    // Main sequential logic: request accounting, conversion engine, FIFOs,
    // output register, fairness counters and observation ports.
    //--------------------------------------------------------------------------
    integer i;
    always @(posedge clk) begin
        if (rst) begin
            fsm_state     <= S_IDLE;
            rd_data       <= {DATA_W{1'b0}};
            rd_ch         <= 1'b0;
            rd_valid      <= 1'b0;
            adc_start     <= 1'b0;
            adc_ch        <= 1'b0;
            discard_count <= 16'd0;
            deliver_count <= 16'd0;
            acc0          <= {CW{1'b0}};
            acc1          <= {CW{1'b0}};
            srv0          <= {CW{1'b0}};
            srv1          <= {CW{1'b0}};
            deliv0        <= {CW{1'b0}};
            deliv1        <= {CW{1'b0}};
            wr0           <= {PW{1'b0}};
            rd0p          <= {PW{1'b0}};
            wr1           <= {PW{1'b0}};
            rd1p          <= {PW{1'b0}};
            cur_ch        <= 1'b0;
            ever_started  <= 1'b0;
            last_start_ch <= 1'b0;
            run_ch        <= 1'b0;
            run_cnt       <= 2'd0;
            rr_ptr        <= 1'b0;
            for (i = 0; i < QD; i = i + 1) begin
                mem0[i] <= {DATA_W{1'b0}};
                mem1[i] <= {DATA_W{1'b0}};
            end
        end else begin
            // ---- Request acceptance accounting -----------------------------
            if (req_valid[0] && req_ready[0]) acc0 <= acc0 + 1'b1;
            if (req_valid[1] && req_ready[1]) acc1 <= acc1 + 1'b1;

            // ---- adc_start is a one-cycle strobe by default ---------------
            adc_start <= 1'b0;

            //==============================================================
            // Conversion engine
            //==============================================================
            case (fsm_state)
                S_IDLE: begin
                    if (pick_valid) begin
                        cur_ch        <= pick_ch;
                        adc_ch        <= pick_ch;
                        ever_started  <= 1'b1;
                        last_start_ch <= pick_ch;
                        if (pick_ch == 1'b0) srv0 <= srv0 + 1'b1;
                        else                 srv1 <= srv1 + 1'b1;
                        adc_start     <= 1'b1;
                        fsm_state     <= need_discard ? S_WAIT_DISC : S_WAIT_CONV;
                    end
                end

                S_OUT: begin
                    // Engine idle while a reading is held for the reader.
                    if (pick_valid) begin
                        cur_ch        <= pick_ch;
                        adc_ch        <= pick_ch;
                        ever_started  <= 1'b1;
                        last_start_ch <= pick_ch;
                        if (pick_ch == 1'b0) srv0 <= srv0 + 1'b1;
                        else                 srv1 <= srv1 + 1'b1;
                        adc_start     <= 1'b1;
                        fsm_state     <= need_discard ? S_WAIT_DISC : S_WAIT_CONV;
                    end else if (out_fire && !load_en) begin
                        // Last held reading retired, nothing else to present.
                        fsm_state <= S_IDLE;
                    end
                end

                S_WAIT_DISC: begin
                    if (adc_valid) begin
                        // Discard this result, count it, and immediately start
                        // the real conversion for the same channel.
                        discard_count <= discard_count + 16'd1;
                        adc_ch        <= cur_ch;
                        adc_start     <= 1'b1;
                        fsm_state     <= S_WAIT_CONV;
                    end
                end

                S_WAIT_CONV: begin
                    if (adc_valid) begin
                        // Push the real result into the channel's result FIFO.
                        if (cur_ch == 1'b0) begin
                            mem0[wr0[AW-1:0]] <= adc_data;
                            wr0               <= wr0 + 1'b1;
                        end else begin
                            mem1[wr1[AW-1:0]] <= adc_data;
                            wr1               <= wr1 + 1'b1;
                        end

                        // Packed launch of the next conversion on this edge.
                        if (pick_valid) begin
                            cur_ch        <= pick_ch;
                            adc_ch        <= pick_ch;
                            ever_started  <= 1'b1;
                            last_start_ch <= pick_ch;
                            if (pick_ch == 1'b0) srv0 <= srv0 + 1'b1;
                            else                 srv1 <= srv1 + 1'b1;
                            adc_start <= 1'b1;
                            fsm_state <= need_discard ? S_WAIT_DISC : S_WAIT_CONV;
                        end else begin
                            // Engine goes idle; S_OUT if a reading is or will
                            // be held, otherwise plain S_IDLE.
                            fsm_state <= (rd_valid || load_en) ? S_OUT : S_IDLE;
                        end
                    end
                end

                default: begin
                    fsm_state <= S_IDLE;
                end
            endcase

            //==============================================================
            // Output register / result FIFO pops.  The round-robin pointer is
            // updated on every presented reading so that, when both result
            // FIFOs are non-empty, the next presentation switches channel
            // (strict alternation).  The actual fairness bound is enforced
            // combinationally by the output arbiter above.
            //==============================================================
            if (load_en) begin
                if (load_sel == 1'b0) begin
                    rd_data <= mem0[rd0p[AW-1:0]];
                    rd0p    <= rd0p + 1'b1;
                    deliv0  <= deliv0 + 1'b1;
                end else begin
                    rd_data <= mem1[rd1p[AW-1:0]];
                    rd1p    <= rd1p + 1'b1;
                    deliv1  <= deliv1 + 1'b1;
                end
                rd_ch    <= load_sel;
                rd_valid <= 1'b1;
                // Prefer the other channel for the next tie-break.
                rr_ptr   <= load_sel ^ 1'b1;
                // Consecutive-run bookkeeping: a different channel resets the
                // run to one; the same channel extends it (capped at two).
                if (run_ch == load_sel)
                    run_cnt <= (run_cnt == 2'd2) ? 2'd2 : run_cnt + 2'd1;
                else begin
                    run_ch  <= load_sel;
                    run_cnt <= 2'd1;
                end
            end else if (out_fire) begin
                rd_valid <= 1'b0;
            end

            if (out_fire) deliver_count <= deliver_count + 16'd1;
        end
    end

endmodule
