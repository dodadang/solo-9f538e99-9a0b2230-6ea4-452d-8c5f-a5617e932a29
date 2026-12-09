//==============================================================================
// tb_skew.v -- optional skewed "reader stops collecting" corner scenario.
//
// Traffic (origin t0 = first request issue of the voltage channel ch0):
//   * ch0 (voltage) raises four back-to-back requests at t0;
//   * the reader keeps rd_ready LOW for SKEW_STALL cycles after t0 and is
//     continuously ready from then on;
//   * ch1 (current) raises exactly one request at origin cycle +22.
//
// With adc_delay = 4 all five valid readings must be delivered within
// origin + 75 cycles.  The first strobe after reset and every channel switch
// discards the first sample; same-channel back-to-back conversions do not.
//
// Same @@CYC / @@ACK / @@CSTART / @@CDONE / @@DELIVER / @@CHECK / @@END line
// protocol as tb_sample.v so app/traceparse.py can parse this run unchanged.
//==============================================================================

`timescale 1ns/1ps

module tb_skew;

    localparam integer DATA_W = 12;
    localparam integer CH0_N  = 4;
    localparam integer CH1_N  = 1;
    localparam integer TOTAL  = CH0_N + CH1_N; // 5 deliveries
    localparam integer DEADLINE_CYCLES = 75;   // origin -> last delivery bound
    localparam integer CH1_ISSUE_OFFSET = 22;  // ch1 request at origin + 22

    reg clk;
    reg rst;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer ADC_DELAY;
    integer SKEW_STALL;

    reg [1:0] req_valid;
    wire [1:0] req_ready;

    wire [DATA_W-1:0] rd_data;
    wire              rd_ch;
    wire              rd_valid;
    reg               rd_ready;

    wire              adc_start;
    wire              adc_ch;
    wire [DATA_W-1:0] adc_data;
    wire              adc_valid;

    adc_sample_ctrl #(.DATA_W(DATA_W), .Q_DEPTH(4)) dut (
        .clk(clk), .rst(rst),
        .req_valid(req_valid), .req_ready(req_ready),
        .rd_data(rd_data), .rd_ch(rd_ch), .rd_valid(rd_valid), .rd_ready(rd_ready),
        .adc_start(adc_start), .adc_ch(adc_ch),
        .adc_data(adc_data), .adc_valid(adc_valid),
        .discard_count(), .deliver_count(), .fsm_state()
    );

    adc_model #(.DATA_W(DATA_W), .DELAY(4)) adc (
        .clk(clk), .rst(rst),
        .adc_start(adc_start), .adc_ch(adc_ch),
        .adc_data(adc_data), .adc_valid(adc_valid)
    );

    //--------------------------------------------------------------------------
    // Reader: held not-ready for SKEW_STALL cycles after the origin, then
    // continuously ready from the origin+SKEW_STALL edge itself.  The stall
    // covers the SKEW_STALL edges (origin+1 .. origin+SKEW_STALL); readiness
    // therefore starts once the elapsed count reaches SKEW_STALL-1 during the
    // edge whose cycle number is origin+SKEW_STALL.  Driven combinationally
    // from the origin cycle so the first ready edge lands exactly on time.
    //--------------------------------------------------------------------------
    integer cyc;
    integer origin_cyc;     // TB cycle of ch0's first request issue
    reg     origin_seen;
    always @(*) begin
        if (rst || !origin_seen)
            rd_ready = 1'b0;
        else
            rd_ready = ((cyc - origin_cyc) >= (SKEW_STALL - 1));
    end

    task automatic send_n;
        input integer ch;
        input integer n;
        integer h;
        begin
            @(negedge clk);
            req_valid[ch] = 1'b1;
            for (h = 0; h < n; h = h + 1) begin
                @(posedge clk);
                while (req_ready[ch] !== 1'b1) @(posedge clk);
            end
            @(negedge clk);
            req_valid[ch] = 1'b0;
        end
    endtask

    initial begin
        if ($value$plusargs("adc_delay=%d", ADC_DELAY)) ;
        else ADC_DELAY = 4;
        if ($value$plusargs("skew_stall=%d", SKEW_STALL)) ;
        else SKEW_STALL = 36;

        $display("@@META scenario=skew_stall adc_delay=%0d skew_stall=%0d n_req=%0d",
                 ADC_DELAY, SKEW_STALL, TOTAL);

        rst       = 1'b1;
        req_valid = 2'b00;
        origin_seen = 1'b0;
        origin_cyc  = 0;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // Voltage channel: four back-to-back requests; the first request
        // issue (captured by the monitor) is the timing origin.
        send_n(0, CH0_N);
    end

    // Current channel requester: after the origin, wait 21 more full cycles,
    // then drive req_valid[1] high from the negedge before edge origin+22 and
    // hold it until that edge's handshake.
    always begin
        wait (origin_seen === 1'b1);
        repeat (CH1_ISSUE_OFFSET - 1) @(posedge clk);
        @(negedge clk);
        req_valid[1] = 1'b1;
        @(posedge clk);
        while (req_ready[1] !== 1'b1) @(posedge clk);
        @(negedge clk);
        req_valid[1] = 1'b0;
        // Park until reset so this driver never restarts within the run.
        wait (rst === 1'b1);
    end

    // Watchdog.
    initial begin
        #400000;                              // 4000 cycles
        $display("@@END result=TIMEOUT cyc=%0d", cyc);
        $finish;
    end

    //--------------------------------------------------------------------------
    // Monitor / trace (same protocol as tb_sample.v).
    //--------------------------------------------------------------------------
    integer n_ack0, n_ack1;
    integer n_deliv, n_deliv_ch0, n_deliv_ch1;
    integer n_disc_obs, n_disc_expect;
    reg     last_strobe_ch, any_strobe;
    integer cseq, open_seq, open_ch, open_disc;
    integer finish_ctr;
    integer last_deliv_cyc;
    reg     finished;
    reg     hold_ok;
    reg [DATA_W-1:0] hold_data;
    reg              hold_ch;

    initial begin
        cyc = 0; n_ack0 = 0; n_ack1 = 0; n_deliv = 0;
        n_deliv_ch0 = 0; n_deliv_ch1 = 0; n_disc_obs = 0; n_disc_expect = 0;
        any_strobe = 1'b0; last_strobe_ch = 1'b0;
        cseq = 0; open_seq = 0; open_ch = 0; open_disc = 0;
        finish_ctr = 0; finished = 1'b0; last_deliv_cyc = 0;
        hold_ok = 1'b1; hold_data = {DATA_W{1'b0}}; hold_ch = 1'b0;
    end

    always @(posedge clk) begin
        cyc = cyc + 1;

        $display(
            "@@CYC c=%0d rst=%0d st=%0d v0=%0d r0=%0d v1=%0d r1=%0d dv=%0d dr=%0d dc=%0d dd=%03h as=%0d ac=%0d av=%0d ad=%03h a0=%0d s0=%0d a1=%0d s1=%0d dsc=%0d",
            cyc, rst, dut.fsm_state,
            req_valid[0], req_ready[0], req_valid[1], req_ready[1],
            rd_valid, rd_ready, rd_ch, rd_data,
            adc_start, adc_ch, adc_valid, adc_data,
            dut.acc0, dut.srv0, dut.acc1, dut.srv1, dut.discard_count
        );

        // Output hold check: while valid and not handshaking, data/ch stable.
        if (rd_valid && !rd_ready) begin
            if (n_deliv == 0 || last_deliv_cyc == cyc - 1) begin
                hold_data = rd_data; hold_ch = rd_ch;
            end else if (rd_data !== hold_data || rd_ch !== hold_ch) begin
                hold_ok = 1'b0;
            end
        end

        // Timing origin: first active edge where the voltage requester raises
        // req_valid[0].
        if (!origin_seen && req_valid[0]) begin
            origin_seen = 1'b1;
            origin_cyc  = cyc;
        end

        if (req_valid[0] && req_ready[0]) begin
            n_ack0 = n_ack0 + 1;
            $display("@@ACK ch=0 cyc=%0d n=%0d", cyc, n_ack0);
        end
        if (req_valid[1] && req_ready[1]) begin
            n_ack1 = n_ack1 + 1;
            $display("@@ACK ch=1 cyc=%0d n=%0d", cyc, n_ack1);
        end

        if (adc_start) begin
            cseq = cseq + 1;
            open_seq = cseq; open_ch = adc_ch;
            open_disc = (dut.fsm_state == 3'd1) ? 1 : 0;
            if (!any_strobe || (adc_ch != last_strobe_ch))
                n_disc_expect = n_disc_expect + 1;
            any_strobe     = 1'b1;
            last_strobe_ch = adc_ch;
            $display("@@CSTART seq=%0d ch=%0d cyc=%0d disc=%0d",
                     cseq, adc_ch, cyc, open_disc);
        end
        if (adc_valid) begin
            $display("@@CDONE seq=%0d ch=%0d cyc=%0d disc=%0d data=%03h",
                     open_seq, open_ch, cyc, open_disc, adc_data);
            if (open_disc) n_disc_obs = n_disc_obs + 1;
        end
        if (rd_valid && rd_ready) begin
            n_deliv = n_deliv + 1;
            last_deliv_cyc = cyc;
            if (rd_ch == 1'b0) n_deliv_ch0 = n_deliv_ch0 + 1;
            else               n_deliv_ch1 = n_deliv_ch1 + 1;
            $display("@@DELIVER ch=%0d cyc=%0d data=%03h n=%0d",
                     rd_ch, cyc, rd_data, n_deliv);
        end

        if (n_deliv >= TOTAL) begin
            finish_ctr = finish_ctr + 1;
            if (finish_ctr >= 6 && !finished) begin
                finished = 1'b1;
                begin : report
                    integer span;
                    span = last_deliv_cyc - origin_cyc;
                    $display("@@CHECK name=skew_acks pass=%0d detail=ack0=%0d,ack1=%0d",
                             (n_ack0 == CH0_N && n_ack1 == CH1_N) ? 1 : 0,
                             n_ack0, n_ack1);
                    $display("@@CHECK name=skew_deliveries pass=%0d detail=ch0=%0d,ch1=%0d",
                             (n_deliv_ch0 == CH0_N && n_deliv_ch1 == CH1_N) ? 1 : 0,
                             n_deliv_ch0, n_deliv_ch1);
                    // First strobe discard + one ch0->ch1 switch discard.
                    $display("@@CHECK name=skew_discard_rule pass=%0d detail=disc=%0d,expect=%0d,dut=%0d",
                             (n_disc_obs == n_disc_expect &&
                              dut.discard_count == n_disc_expect[15:0]) ? 1 : 0,
                             n_disc_obs, n_disc_expect, dut.discard_count);
                    $display("@@CHECK name=skew_no_pending pass=%0d detail=a0s0=%0d/%0d,a1s1=%0d/%0d",
                             (dut.acc0 == dut.srv0 && dut.acc1 == dut.srv1) ? 1 : 0,
                             dut.acc0, dut.srv0, dut.acc1, dut.srv1);
                    $display("@@CHECK name=skew_output_hold_stable pass=%0d detail=hold_ok=%0d",
                             hold_ok, hold_ok);
                    $display("@@CHECK name=skew_deadline_75 pass=%0d detail=origin=%0d,last=%0d,span=%0d,bound=%0d",
                             (span <= DEADLINE_CYCLES) ? 1 : 0,
                             origin_cyc, last_deliv_cyc, span, DEADLINE_CYCLES);
                    $display("@@CHECK name=skew_ch1_accept_origin_plus_22 pass=%0d detail=ch1_accept=%0d,origin=%0d,offset=%0d",
                             (ch1_accept_cyc - origin_cyc == CH1_ISSUE_OFFSET) ? 1 : 0,
                             ch1_accept_cyc, origin_cyc, ch1_accept_cyc - origin_cyc);
                    $display("@@END result=OK cyc=%0d ack0=%0d ack1=%0d deliv=%0d disc=%0d origin=%0d span=%0d",
                             cyc, n_ack0, n_ack1, n_deliv, n_disc_obs,
                             origin_cyc, span);
                end
                $finish;
            end
        end else begin
            finish_ctr = 0;
        end
    end

    // Helper register recording ch1's single acceptance cycle.
    integer ch1_accept_cyc;
    initial ch1_accept_cyc = 0;
    always @(posedge clk) begin
        if (!rst && req_valid[1] && req_ready[1] && ch1_accept_cyc == 0)
            ch1_accept_cyc = cyc;
    end

endmodule
