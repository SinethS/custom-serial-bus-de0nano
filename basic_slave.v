`timescale 1ns / 1ps

// ============================================================================
// Module: basic_slave
// Description:
//   Standard 4K local memory slave. Deserializes 24-bit request frames,
//   writes to local RAM or reads and serializes an 8-bit response.
// ============================================================================
module basic_slave #(
    parameter ADDR_WIDTH = 12,
    parameter DATA_WIDTH = 8,
    parameter RW_BIT     = 1
)(
    input  wire clk,
    input  wire rst_n,          // Active-low reset

    input  wire sel_i,          // Chip select from address decoder
    input  wire rx_ser_i,       // Serial request frame {addr, we, wdata}
    input  wire rx_val_i,       // Frame start strobe

    output wire tx_ser_o,       // Serial read data output
    output wire tx_val_o        // Active-high during response frame
);

    // 16-byte local memory
    reg [DATA_WIDTH-1:0] ram [0:15];

    // Frame capture signals from deserializer
    wire                  rx_we;
    wire [14:0]           rx_addr;
    wire [DATA_WIDTH-1:0] rx_wdata;
    wire                  rx_done;

    addr_data_deserializer #(
        .ADDR_W (15),
        .RW     (RW_BIT),
        .DATA_W (DATA_WIDTH)
    ) u_rx_deser (
        .clk         (clk),
        .rst         (rst_n),
        .cs_i        (sel_i),
        .addr_data_i (rx_ser_i),
        .valid_i     (rx_val_i),
        .we_o        (rx_we),
        .addr_o      (rx_addr),
        .wdata_o     (rx_wdata),
        .frame_done  (rx_done)
    );

    reg [DATA_WIDTH-1:0] tx_byte;
    reg                  tx_start;
    integer              k;

    // RAM read/write access
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_byte  <= {DATA_WIDTH{1'b0}};
            tx_start <= 1'b0;
            for (k = 0; k < 16; k = k + 1) begin
                ram[k] <= {DATA_WIDTH{1'b0}};
            end
        end else begin
            tx_start <= 1'b0;

            if (rx_done) begin
                if (rx_we) begin
                    ram[rx_addr[3:0]] <= rx_wdata;
                end else begin
                    tx_byte  <= ram[rx_addr[3:0]];
                    tx_start <= 1'b1;
                end
            end
        end
    end

    // Response serializer
    Serializer u_tx_ser (
        .clk_in         (clk),
        .rst_n          (rst_n),
        .data_in        (tx_byte),
        .data_valid     (tx_start),
        .serial_out     (tx_ser_o),
        .data_valid_out (tx_val_o),
        .done           ()
    );

endmodule