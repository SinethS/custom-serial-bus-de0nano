`timescale 1ns / 1ps

// ============================================================================
// Module: bus_master
// Description:
//   Programmable serial bus master node with an integrated transaction table.
//   Selects and streams 24-bit command frames ({address, RW, wdata}) serially 
//   upon arbitration grant and deserializes the 8-bit read responses.
// ============================================================================
module bus_master #(
    parameter ADDR_WIDTH     = 15,
    parameter DATA_WIDTH     = 8,
    parameter RW_WIDTH       = 1,
    parameter TABLE_ENTRIES  = 8,
    parameter INIT_TXN_INDEX = 0,    // Default starting transaction
    parameter HOLD_CYCLES    = 0,    // Startup delay after reset deassertion
    parameter TX_HOLD_CYCLES = 26    // Cycles to hold bus ownership during serial write
)(
    input  wire        clk,
    input  wire        rst_n,             // Active-low asynchronous reset

    // Transaction Select (connected to DIP switches)
    input  wire [3:0]  packet_sel_i,
	  input  wire        btn_trigger_i, 

    // Arbiter Handshake
    output reg         bus_req_o,
    input  wire        bus_gnt_i,

    // Serial Transmit Interface (to Bus Interconnect)
    output wire        tx_serial_data_o,   // Serial {addr, we, wdata} MSB-first
    output wire        tx_frame_strobe_o,  // 1-cycle start-of-frame pulse
    output wire        master_ready_o,     // Signals master readiness for return data

    // Serial Receive Interface (from Slaves)
    input  wire        rx_serial_data_i,   // Serial read data MSB-first
    input  wire        rx_frame_valid_i    // Response frame valid strobe
);

    // ------------------------------------------------------------------------
    // FSM State Encoding
    // ------------------------------------------------------------------------
    localparam ST_INIT_WAIT   = 2'd0,
               ST_STANDBY     = 2'd1,
               ST_ARBITRATE   = 2'd2,
               ST_ACTIVE_XFER = 2'd3;

    reg [1:0]  current_state;
    reg [31:0] init_delay_counter;
    reg [31:0] hold_timer;

    // Transaction Storage Memory Tables (1-indexed, entry 0 reserved for idle)
    reg [DATA_WIDTH-1:0] txn_write_data   [1:TABLE_ENTRIES];
    reg [ADDR_WIDTH-1:0] txn_address      [1:TABLE_ENTRIES];
    reg                  txn_write_enable [1:TABLE_ENTRIES];
    reg [DATA_WIDTH-1:0] txn_read_buffer  [1:TABLE_ENTRIES];

    reg [3:0]  entry_index;
    integer    tbl_idx;

    // Master is continuously ready to receive response bytes
    assign master_ready_o = 1'b1;

    // ------------------------------------------------------------------------
    // Outgoing Request Serialization
    // ------------------------------------------------------------------------
    reg serializer_kick;

    addr_serializer #(
        .ADDR_W (ADDR_WIDTH),
        .RW     (RW_WIDTH),
        .DATA_W (DATA_WIDTH)
    ) inst_req_serializer (
        .clk             (clk),
        .rst_n           (rst_n),
        .addr_i          ({txn_address[entry_index], txn_write_enable[entry_index]}),
        .wdata_i         (txn_write_data[entry_index]),
        .valid_i         (serializer_kick),
        .serial_out      (tx_serial_data_o),
        .frame_valid_out (tx_frame_strobe_o)
    );

    // ------------------------------------------------------------------------
    // Incoming Response Deserialization
    // ------------------------------------------------------------------------
    wire [DATA_WIDTH-1:0] unpacked_rx_data;
    wire                  unpacked_rx_valid;
    reg                   unpacked_rx_valid_d1;

    wire rx_capture_pulse = unpacked_rx_valid && !unpacked_rx_valid_d1;

    deserializer inst_resp_deserializer (
        .clk_in        (clk),
        .rst_n         (rst_n),
        .serial_in     (rx_serial_data_i),
        .data_valid_in (rx_frame_valid_i),
        .data_out      (unpacked_rx_data),
        .data_valid    (unpacked_rx_valid)
    );

    // ------------------------------------------------------------------------
    // Main Control FSM & Transaction Table Setup
    // ------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            current_state        <= ST_INIT_WAIT;
            init_delay_counter   <= 32'd0;
            hold_timer           <= 32'd0;
            bus_req_o            <= 1'b0;
            serializer_kick      <= 1'b0;
            unpacked_rx_valid_d1 <= 1'b0;
            entry_index          <= INIT_TXN_INDEX[3:0];

            // Clear transaction memories
            for (tbl_idx = 1; tbl_idx <= TABLE_ENTRIES; tbl_idx = tbl_idx + 1) begin
                txn_address[tbl_idx]      <= {ADDR_WIDTH{1'b0}};
                txn_write_data[tbl_idx]   <= {DATA_WIDTH{1'b0}};
                txn_write_enable[tbl_idx] <= 1'b0;
                txn_read_buffer[tbl_idx]  <= {DATA_WIDTH{1'b0}};
            end

            // ----------------------------------------------------------------
            // Pre-programmed Transaction Memory Table
            // ----------------------------------------------------------------
            // Entry 1: Write Remote Slave (0x4001) <- 0x03
            txn_address[1] <= 15'h4001; txn_write_data[1] <= 8'h03; txn_write_enable[1] <= 1'b1;
            // Entry 2: Read Remote Slave (0x4001)
            txn_address[2] <= 15'h4001; txn_write_data[2] <= 8'h00; txn_write_enable[2] <= 1'b0;
            // Entry 3: Write Local Slave 3 (0x2005) <- 0x02
            txn_address[3] <= 15'h2005; txn_write_data[3] <= 8'h02; txn_write_enable[3] <= 1'b1;
            // Entry 4: Read Local Slave 3 (0x2005)
            txn_address[4] <= 15'h2005; txn_write_data[4] <= 8'h00; txn_write_enable[4] <= 1'b0;
            // Entry 5: Write Local Slave 1 (0x0001) <- 0x04
            txn_address[5] <= 15'h0001; txn_write_data[5] <= 8'h04; txn_write_enable[5] <= 1'b1;
            // Entry 6: Read Local Slave 1 (0x0001)
            txn_address[6] <= 15'h0001; txn_write_data[6] <= 8'h00; txn_write_enable[6] <= 1'b0;
            // Entry 7: Write Local Slave 2 Split (0x1008) <- 0x04
            txn_address[7] <= 15'h1008; txn_write_data[7] <= 8'h04; txn_write_enable[7] <= 1'b1;
            // Entry 8: Read Local Slave 2 Split (0x1008)
            txn_address[8] <= 15'h1008; txn_write_data[8] <= 8'h00; txn_write_enable[8] <= 1'b0;

        end else begin
            serializer_kick      <= 1'b0;
            unpacked_rx_valid_d1 <= unpacked_rx_valid;

            case (current_state)
                // ------------------------------------------------------------
                // ST_INIT_WAIT: Wait for post-reset holdoff cycles
                // ------------------------------------------------------------
                ST_INIT_WAIT: begin
                    serializer_kick <= 1'b0;
                    if (init_delay_counter >= HOLD_CYCLES) begin
                        current_state      <= ST_STANDBY;
                        init_delay_counter <= 32'd0;
                    end else begin
                        init_delay_counter <= init_delay_counter + 1'b1;
                    end
                end

                // ------------------------------------------------------------
                // ST_STANDBY: Idle until a valid packet select arrives
                // ------------------------------------------------------------
                ST_STANDBY: begin
                    if (|packet_sel_i && (packet_sel_i <= TABLE_ENTRIES) && ~btn_trigger_i) begin
                        entry_index   <= packet_sel_i;
                        bus_req_o     <= 1'b1;
                        current_state <= ST_ARBITRATE;
                    end else begin
                        bus_req_o <= 1'b0;
                    end
                end

                // ------------------------------------------------------------
                // ST_ARBITRATE: Assert request until arbiter grants ownership
                // ------------------------------------------------------------
                ST_ARBITRATE: begin
                    if (bus_gnt_i) begin
                        serializer_kick <= 1'b1;  // Trigger 24-bit frame serialization
                        hold_timer      <= 32'd0;
                        current_state   <= ST_ACTIVE_XFER;
                    end
                end

                // ------------------------------------------------------------
                // ST_ACTIVE_XFER: Transfer actively streaming
                // ------------------------------------------------------------
                ST_ACTIVE_XFER: begin
                    if (txn_write_enable[entry_index]) begin
                        // Write transaction: Hold bus until frame clears the serializer
                        if (hold_timer >= TX_HOLD_CYCLES) begin
                            bus_req_o     <= 1'b0;
                            hold_timer    <= 32'd0;
                            current_state <= ST_INIT_WAIT;
                        end else begin
                            hold_timer <= hold_timer + 1'b1;
                        end
                    end else begin
                        // Read transaction: Wait indefinitely for slave response pulse
                        if (rx_capture_pulse) begin
                            txn_read_buffer[entry_index] <= unpacked_rx_data;
                            bus_req_o                    <= 1'b0;
                            current_state                <= ST_INIT_WAIT;
                        end
                    end
                end

                default: current_state <= ST_STANDBY;
            endcase
        end
    end

endmodule