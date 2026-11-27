`timescale 1ns / 1ps

// ============================================================================
// Module: addr_redirect (Unified Single-Entity Address Router)
// Description:
//   Combines early tap sniffing, deterministic Boolean address decoding, 
//   and the shift-register delay line into a single module.
//   Replaces the separate addr_decoder.v sub-module and eliminates casez wildcards.
// ============================================================================
module addr_redirect #(
    parameter NUM_SLAVES = 3,
    parameter OUT_DELAY  = 6           // Cycles frame is delayed to align with selects
)(
    input  wire clk,
    input  wire rst_n,

    input  wire serial_in,        // Serial frame line, MSB first
    input  wire frame_valid_in,   // Start strobe

    // Decoded slave select outputs (100% drop-in compatible with serial_system_bus)
    output reg  slave_sel1,
    output reg  slave_sel2,
    output reg  slave_sel3,
    output reg  ext_redirect,
    output reg  addr_invalid,

    // Forwarded, delayed serial frame
    output wire addr_data_o,
    output wire frame_valid_o
);

    // ------------------------------------------------------------------------
    // 1. Sniff the first 4 bits (Bit 14 External Flag + Bits 13:11 Select)
    // ------------------------------------------------------------------------
    reg [3:0] tap_shift;
    reg [2:0] tap_count;
    reg       tap_capturing;
    reg       early_valid;
    reg [3:0] early_bits;
    reg       frame_valid_in_d;

    wire frame_valid_in_rise = frame_valid_in && !frame_valid_in_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tap_shift        <= 4'b0;
            tap_count        <= 3'd0;
            tap_capturing    <= 1'b0;
            early_valid      <= 1'b0;
            early_bits       <= 4'b0;
            frame_valid_in_d <= 1'b0;
        end else begin
            early_valid      <= 1'b0;
            frame_valid_in_d <= frame_valid_in;

            if (!tap_capturing) begin
                if (frame_valid_in_rise) begin
                    tap_shift     <= {3'b0, serial_in};
                    tap_count     <= 3'd1;
                    tap_capturing <= 1'b1;
                end
            end else begin
                tap_shift <= {tap_shift[2:0], serial_in};
                tap_count <= tap_count + 1'b1;

                if (tap_count == 3'd3) begin
                    early_valid   <= 1'b1;
                    early_bits    <= {tap_shift[2:0], serial_in};
                    tap_capturing <= 1'b0;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 2. Direct Boolean Decode Equations (Replaces addr_decoder.v and casez)
    // ------------------------------------------------------------------------
    wire is_ext = early_bits[3]; // Address Bit 14

    // Bit 13:12 == 00 -> Slave 1 (4K)
    wire dec_sel1 = !is_ext && (early_bits[2:1] == 2'b00);

    // Bit 13:12 == 01 -> Slave 2 (4K Split)
    wire dec_sel2 = !is_ext && (early_bits[2:1] == 2'b01);

    // Bit 13:11 == 100 -> Slave 3 (2K), OR any external access routed to bridge
    wire dec_sel3 = is_ext || (!is_ext && (early_bits[2:0] == 3'b100));

    // Flags
    wire dec_ext_redirect = is_ext;
    wire dec_addr_invalid = !is_ext && (early_bits[2:0] > 3'b100);

    // ------------------------------------------------------------------------
    // 3. Two-Stage Latch & Pipeline (Retains exact original timing)
    // ------------------------------------------------------------------------
    reg slave_sel1_r, slave_sel2_r, slave_sel3_r, ext_redirect_r, addr_invalid_r;

    // Stage 1: Latch decode result and hold it across the transaction
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            slave_sel1_r   <= 1'b0;
            slave_sel2_r   <= 1'b0;
            slave_sel3_r   <= 1'b0;
            ext_redirect_r <= 1'b0;
            addr_invalid_r <= 1'b0;
        end else if (early_valid) begin
            slave_sel1_r   <= dec_sel1;
            slave_sel2_r   <= dec_sel2;
            slave_sel3_r   <= dec_sel3;
            ext_redirect_r <= dec_ext_redirect;
            addr_invalid_r <= dec_addr_invalid;
        end else if (frame_valid_in_rise) begin
            // Clear on arrival of the next frame
            slave_sel1_r   <= 1'b0;
            slave_sel2_r   <= 1'b0;
            slave_sel3_r   <= 1'b0;
            ext_redirect_r <= 1'b0;
            addr_invalid_r <= 1'b0;
        end
    end

    // Stage 2: Output register for clean FPGA timing closure
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            slave_sel1   <= 1'b0;
            slave_sel2   <= 1'b0;
            slave_sel3   <= 1'b0;
            ext_redirect <= 1'b0;
            addr_invalid <= 1'b0;
        end else begin
            slave_sel1   <= slave_sel1_r;
            slave_sel2   <= slave_sel2_r;
            slave_sel3   <= slave_sel3_r;
            ext_redirect <= ext_redirect_r;
            addr_invalid <= addr_invalid_r;
        end
    end

    // ------------------------------------------------------------------------
    // 4. Shift Register Delay Line (Holds serial frame until selects settle)
    // ------------------------------------------------------------------------
    reg [OUT_DELAY-1:0] serial_delay;
    reg [OUT_DELAY-1:0] valid_delay;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            serial_delay <= {OUT_DELAY{1'b0}};
            valid_delay  <= {OUT_DELAY{1'b0}};
        end else begin
            serial_delay <= {serial_delay[OUT_DELAY-2:0], serial_in};
            valid_delay  <= {valid_delay[OUT_DELAY-2:0], frame_valid_in};
        end
    end

    assign addr_data_o   = serial_delay[OUT_DELAY-1];
    assign frame_valid_o = valid_delay[OUT_DELAY-1];

endmodule


//module addr_redirect #(
//    parameter NUM_SLAVES = 3,
//    parameter SEL_W      = 3,
//    parameter TAP_BITS   = SEL_W + 1,  // external-flag + slave-select bits (4)
//    parameter OUT_DELAY  = 6           // cycles the whole frame is held back, >= TAP_BITS+2 (one extra cycle for the added decode-result FF stage below) so slave_sel* is stable first
//)(
//    input  wire clk,
//    input  wire rst_n,
//
//    input  wire serial_in,        // serial frame line, MSB first
//    input  wire frame_valid_in,   // strobe: a new frame starts now
//
//    // decoded one cycle after the first TAP_BITS bits arrive (an extra FF
//    // stage beyond the decode itself, to ease timing), held until the next
//    // frame starts
//    output reg  slave_sel1,
//    output reg  slave_sel2,
//    output reg  slave_sel3,
//    output reg  ext_redirect,  // alongside slave_sel3 only for an external address - tells S2 to bridge, not service
//    output reg  addr_invalid,
//
//    // serial_in/frame_valid_in, delayed OUT_DELAY cycles, forwarded as-is
//    output wire addr_data_o,
//    output wire frame_valid_o
//);
//
//    localparam TAP_CNT_W = $clog2(TAP_BITS + 1);
//
//    // ---------------------------------------------------------
//    // Tap capture: shift in just the first TAP_BITS bits of each frame to
//    // decide the slave select early - the rest of the frame is never
//    // inspected here, only delayed and passed through below.
//    // ---------------------------------------------------------
//    reg [TAP_BITS-1:0]   tap_shift;
//    reg [TAP_CNT_W-1:0]  tap_count;
//    reg                  tap_capturing;
//    reg                  early_valid;
//    reg [TAP_BITS-1:0]   early_bits;
//    reg                  frame_valid_in_d;
//
//    wire [TAP_BITS-1:0] tap_shift_next = {tap_shift[TAP_BITS-2:0], serial_in};
//    // Only start a capture on frame_valid_in's rising edge, not merely
//    // while tap_capturing happens to be low - guards against frame_valid_in
//    // being (or becoming) high for more than one cycle re-triggering a
//    // fresh 3-bit capture partway through the same 24-bit frame instead of
//    // waiting for the next frame.
//    wire frame_valid_in_rise = frame_valid_in && !frame_valid_in_d;
//
//    always @(posedge clk or negedge rst_n) begin
//        if (!rst_n) begin
//            tap_shift        <= {TAP_BITS{1'b0}};
//            tap_count        <= {TAP_CNT_W{1'b0}};
//            tap_capturing     <= 1'b0;
//            early_valid       <= 1'b0;
//            early_bits        <= {TAP_BITS{1'b0}};
//            frame_valid_in_d  <= 1'b0;
//        end else begin
//            early_valid      <= 1'b0;
//            frame_valid_in_d <= frame_valid_in;
//
//            if (!tap_capturing) begin
//                if (frame_valid_in_rise) begin
//                    tap_shift     <= tap_shift_next;
//                    tap_count     <= {{(TAP_CNT_W-1){1'b0}}, 1'b1};
//                    tap_capturing <= 1'b1;
//                end
//            end else begin
//                tap_shift <= tap_shift_next;
//                tap_count <= tap_count + 1'b1;
//
//                if ((tap_count + 1'b1) == TAP_BITS) begin
//                    early_valid   <= 1'b1;
//                    early_bits    <= tap_shift_next;
//                    tap_capturing <= 1'b0;
//                end
//            end
//        end
//    end
//
//    wire dec_sel1, dec_sel2, dec_sel3, dec_ext_redirect, dec_addr_invalid;
//
//    addr_decoder #(
//        .NUM_SLAVES (NUM_SLAVES),
//        .SEL_W      (SEL_W)
//    ) u_addr_decoder (
//        .sel_bits     (early_bits),
//        .valid_i      (early_valid),
//        .slave_sel1   (dec_sel1),
//        .slave_sel2   (dec_sel2),
//        .slave_sel3   (dec_sel3),
//        .ext_redirect (dec_ext_redirect),
//        .addr_invalid (dec_addr_invalid)
//    );
//
//    // Stage 1: latch the decode result and hold it for the whole
//    // transaction, clearing only when the next frame starts.
//    reg slave_sel1_r, slave_sel2_r, slave_sel3_r, ext_redirect_r, addr_invalid_r;
//
//    always @(posedge clk or negedge rst_n) begin
//        if (!rst_n) begin
//            slave_sel1_r   <= 1'b0;
//            slave_sel2_r   <= 1'b0;
//            slave_sel3_r   <= 1'b0;
//            ext_redirect_r <= 1'b0;
//            addr_invalid_r <= 1'b0;
//        end else if (early_valid) begin
//            slave_sel1_r   <= dec_sel1;
//            slave_sel2_r   <= dec_sel2;
//            slave_sel3_r   <= dec_sel3;
//            ext_redirect_r <= dec_ext_redirect;
//            addr_invalid_r <= dec_addr_invalid;
//        end else if (frame_valid_in_rise) begin
//            slave_sel1_r   <= 1'b0;
//            slave_sel2_r   <= 1'b0;
//            slave_sel3_r   <= 1'b0;
//            ext_redirect_r <= 1'b0;
//            addr_invalid_r <= 1'b0;
//        end
//    end
//
//    // Stage 2: one extra FF of latency on the decode result (eases timing
//    // on the decoder's combinational path) - OUT_DELAY above accounts for
//    // this extra cycle so the forwarded frame still only reaches the slave
//    // once slave_sel* here has settled.
//    always @(posedge clk or negedge rst_n) begin
//        if (!rst_n) begin
//            slave_sel1   <= 1'b0;
//            slave_sel2   <= 1'b0;
//            slave_sel3   <= 1'b0;
//            ext_redirect <= 1'b0;
//            addr_invalid <= 1'b0;
//        end else begin
//            slave_sel1   <= slave_sel1_r;
//            slave_sel2   <= slave_sel2_r;
//            slave_sel3   <= slave_sel3_r;
//            ext_redirect <= ext_redirect_r;
//            addr_invalid <= addr_invalid_r;
//        end
//    end
//
//    // ---------------------------------------------------------
//    // Pure delay line: forward serial_in/frame_valid_in unchanged,
//    // OUT_DELAY cycles later, so the slave sees the frame only after
//    // slave_sel* above has settled.
//    // ---------------------------------------------------------
//    reg [OUT_DELAY-1:0] serial_delay;
//    reg [OUT_DELAY-1:0] valid_delay;
//
//    always @(posedge clk or negedge rst_n) begin
//        if (!rst_n) begin
//            serial_delay <= {OUT_DELAY{1'b0}};
//            valid_delay  <= {OUT_DELAY{1'b0}};
//        end else begin
//            serial_delay <= {serial_delay[OUT_DELAY-2:0], serial_in};
//            valid_delay  <= {valid_delay[OUT_DELAY-2:0], frame_valid_in};
//        end
//    end
//
//    assign addr_data_o   = serial_delay[OUT_DELAY-1];
//    assign frame_valid_o = valid_delay[OUT_DELAY-1];
//
//endmodule
