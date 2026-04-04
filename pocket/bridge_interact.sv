//
// bridge_interact.sv — Simple register file for interact menu
// Each 32-bit register at word offset maps directly to 8 bits of status[].
// Register 0 → status[7:0], Register 1 → status[15:8], etc.
//
`default_nettype none

module bridge_interact #(
    parameter NUM_REGS = 8
) (
    input         clk_74a,
    input         clk_sys,
    input  [31:0] bridge_addr,
    input         bridge_wr,
    input  [31:0] bridge_wr_data,
    input         bridge_rd,
    output reg [31:0] bridge_rd_data,
    output reg [127:0] status
);

reg [31:0] regs_74a [0:NUM_REGS-1];

integer k;
initial for (k = 0; k < NUM_REGS; k = k + 1) regs_74a[k] = 32'd0;

always @(posedge clk_74a) begin
    if (bridge_wr && bridge_addr[7:2] < NUM_REGS[5:0])
        regs_74a[bridge_addr[7:2]] <= bridge_wr_data;
    if (bridge_rd) begin
        if (bridge_addr[7:2] < NUM_REGS[5:0])
            bridge_rd_data <= regs_74a[bridge_addr[7:2]];
        else
            bridge_rd_data <= 32'd0;
    end
end

// Sync to clk_sys and pack into status[] — 8 bits per register
reg [31:0] regs_meta [0:NUM_REGS-1];
reg [31:0] regs_sys  [0:NUM_REGS-1];

integer j;
always @(posedge clk_sys) begin
    for (j = 0; j < NUM_REGS; j = j + 1) begin
        regs_meta[j] <= regs_74a[j];
        regs_sys[j]  <= regs_meta[j];
    end
    // Pack: reg[0] → status[7:0], reg[1] → status[15:8], ...
    status <= 128'd0;
    for (j = 0; j < NUM_REGS && j < 16; j = j + 1)
        status[j*8 +: 8] <= regs_sys[j][7:0];
end

endmodule
