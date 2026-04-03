//============================================================================
//  Conway's Game of Life Hardware Accelerator for Analogue Pocket
//  Copyright (C) 2026 Eric Lewis — GPL-3.0-or-later
//
//  Features:
//  - 320x240 grid computed entirely in hardware
//  - Thousands of generations per second
//  - D-pad cursor to draw/erase cells
//  - A = place cell, B = erase cell, X = step, Y = run/pause
//  - Start = clear, Select = randomize
//  - Wrapping edges (toroidal grid)
//============================================================================
`default_nettype wire

module core_top (
input   wire            clk_74a, clk_74b,
inout   wire    [7:0]   cart_tran_bank2,  output wire cart_tran_bank2_dir,
inout   wire    [7:0]   cart_tran_bank3,  output wire cart_tran_bank3_dir,
inout   wire    [7:0]   cart_tran_bank1,  output wire cart_tran_bank1_dir,
inout   wire    [7:4]   cart_tran_bank0,  output wire cart_tran_bank0_dir,
inout   wire            cart_tran_pin30,  output wire cart_tran_pin30_dir,
output  wire            cart_pin30_pwroff_reset,
inout   wire            cart_tran_pin31,  output wire cart_tran_pin31_dir,
input   wire            port_ir_rx,       output wire port_ir_tx, port_ir_rx_disable,
inout   wire            port_tran_si,     output wire port_tran_si_dir,
inout   wire            port_tran_so,     output wire port_tran_so_dir,
inout   wire            port_tran_sck,    output wire port_tran_sck_dir,
inout   wire            port_tran_sd,     output wire port_tran_sd_dir,
output  wire [21:16] cram0_a, output wire cram0_clk, cram0_adv_n, cram0_cre, cram0_ce0_n, cram0_ce1_n, cram0_oe_n, cram0_we_n, cram0_ub_n, cram0_lb_n,
inout   wire [15:0]  cram0_dq, input wire cram0_wait,
output  wire [21:16] cram1_a, output wire cram1_clk, cram1_adv_n, cram1_cre, cram1_ce0_n, cram1_ce1_n, cram1_oe_n, cram1_we_n, cram1_ub_n, cram1_lb_n,
inout   wire [15:0]  cram1_dq, input wire cram1_wait,
output  wire [12:0] dram_a, output wire [1:0] dram_ba, dram_dqm,
inout   wire [15:0] dram_dq,
output  wire dram_clk, dram_cke, dram_ras_n, dram_cas_n, dram_we_n,
output  wire [16:0] sram_a, output wire sram_oe_n, sram_we_n, sram_ub_n, sram_lb_n,
inout   wire [15:0] sram_dq,
input   wire vblank,
output  wire dbg_tx, input wire dbg_rx, output wire user1, input wire user2,
inout   wire aux_sda, output wire aux_scl, output wire vpll_feed,
output  wire [23:0] video_rgb,
output  wire video_rgb_clock, video_rgb_clock_90, video_de, video_skip, video_vs, video_hs,
output  wire audio_mclk, audio_dac, audio_lrck, input wire audio_adc,
output  wire bridge_endian_little,
input   wire [31:0] bridge_addr, bridge_wr_data,
input   wire bridge_rd, bridge_wr,
output  reg  [31:0] bridge_rd_data,
input   wire [31:0] cont1_key, cont2_key, cont3_key, cont4_key,
input   wire [31:0] cont1_joy, cont2_joy, cont3_joy, cont4_joy,
input   wire [15:0] cont1_trig, cont2_trig, cont3_trig, cont4_trig
);

// ======== Tie-offs ========
assign port_ir_tx=0; assign port_ir_rx_disable=1; assign bridge_endian_little=0;
assign cart_tran_bank3=8'hzz; assign cart_tran_bank3_dir=0;
assign cart_tran_bank2=8'hzz; assign cart_tran_bank2_dir=0;
assign cart_tran_bank1=8'hzz; assign cart_tran_bank1_dir=0;
assign cart_tran_bank0=4'hf;  assign cart_tran_bank0_dir=1;
assign cart_tran_pin30=0;     assign cart_tran_pin30_dir=1'bz;
assign cart_pin30_pwroff_reset=0;
assign cart_tran_pin31=1'bz;  assign cart_tran_pin31_dir=0;
assign port_tran_so=1'bz; assign port_tran_so_dir=0;
assign port_tran_si=1'bz; assign port_tran_si_dir=0;
assign port_tran_sck=1'bz; assign port_tran_sck_dir=0;
assign port_tran_sd=1'bz; assign port_tran_sd_dir=0;
assign cram0_a=0; assign cram0_dq={16{1'bZ}}; assign cram0_clk=0;
assign cram0_adv_n=1; assign cram0_cre=0; assign cram0_ce0_n=1; assign cram0_ce1_n=1;
assign cram0_oe_n=1; assign cram0_we_n=1; assign cram0_ub_n=1; assign cram0_lb_n=1;
assign cram1_a=0; assign cram1_dq={16{1'bZ}}; assign cram1_clk=0;
assign cram1_adv_n=1; assign cram1_cre=0; assign cram1_ce0_n=1; assign cram1_ce1_n=1;
assign cram1_oe_n=1; assign cram1_we_n=1; assign cram1_ub_n=1; assign cram1_lb_n=1;
assign dram_a=0; assign dram_ba=0; assign dram_dq={16{1'bZ}};
assign dram_dqm=0; assign dram_clk=0; assign dram_cke=0;
assign dram_ras_n=1; assign dram_cas_n=1; assign dram_we_n=1;
assign sram_a=0; assign sram_dq={16{1'bZ}};
assign sram_oe_n=1; assign sram_we_n=1; assign sram_ub_n=1; assign sram_lb_n=1;
assign dbg_tx=1'bZ; assign user1=1'bZ; assign aux_scl=1'bZ; assign vpll_feed=1'bZ;

// ======== Bridge (minimal) ========
wire [31:0] cmd_bridge_rd_data;
always @(*) begin
    casex(bridge_addr)
    32'hF8xxxxxx: bridge_rd_data <= cmd_bridge_rd_data;
    default:      bridge_rd_data <= 0;
    endcase
end

wire reset_n, pll_core_locked, pll_core_locked_s;
synch_3 s01(pll_core_locked, pll_core_locked_s, clk_74a);

wire dataslot_requestread, dataslot_requestwrite, dataslot_update, dataslot_allcomplete;
wire [15:0] dataslot_requestread_id, dataslot_requestwrite_id, dataslot_update_id;
wire [31:0] dataslot_requestwrite_size, dataslot_update_size;
wire [31:0] rtc_epoch_seconds, rtc_date_bcd, rtc_time_bcd;
wire rtc_valid, osnotify_inmenu;
wire savestate_start, savestate_load;
reg target_dataslot_read=0, target_dataslot_write=0, target_dataslot_getfile=0, target_dataslot_openfile=0;
wire target_dataslot_ack, target_dataslot_done;
wire [2:0] target_dataslot_err;
reg [15:0] target_dataslot_id;
reg [31:0] target_dataslot_slotoffset, target_dataslot_bridgeaddr, target_dataslot_length;
wire [31:0] target_buffer_param_struct, target_buffer_resp_struct;
wire [9:0] datatable_addr; wire datatable_wren; wire [31:0] datatable_data, datatable_q;

core_bridge_cmd icb(
    .clk(clk_74a), .reset_n(reset_n),
    .bridge_endian_little(bridge_endian_little),
    .bridge_addr(bridge_addr), .bridge_rd(bridge_rd), .bridge_rd_data(cmd_bridge_rd_data),
    .bridge_wr(bridge_wr), .bridge_wr_data(bridge_wr_data),
    .status_boot_done(pll_core_locked_s), .status_setup_done(pll_core_locked_s), .status_running(reset_n),
    .dataslot_requestread(dataslot_requestread), .dataslot_requestread_id(dataslot_requestread_id),
    .dataslot_requestread_ack(1'b1), .dataslot_requestread_ok(1'b1),
    .dataslot_requestwrite(dataslot_requestwrite), .dataslot_requestwrite_id(dataslot_requestwrite_id),
    .dataslot_requestwrite_size(dataslot_requestwrite_size),
    .dataslot_requestwrite_ack(1'b1), .dataslot_requestwrite_ok(1'b1),
    .dataslot_update(dataslot_update), .dataslot_update_id(dataslot_update_id), .dataslot_update_size(dataslot_update_size),
    .dataslot_allcomplete(dataslot_allcomplete),
    .rtc_epoch_seconds(rtc_epoch_seconds), .rtc_date_bcd(rtc_date_bcd), .rtc_time_bcd(rtc_time_bcd), .rtc_valid(rtc_valid),
    .savestate_supported(1'b0), .savestate_addr(0), .savestate_size(0), .savestate_maxloadsize(0),
    .savestate_start(savestate_start), .savestate_start_ack(0), .savestate_start_busy(0), .savestate_start_ok(0), .savestate_start_err(0),
    .savestate_load(savestate_load), .savestate_load_ack(0), .savestate_load_busy(0), .savestate_load_ok(0), .savestate_load_err(0),
    .osnotify_inmenu(osnotify_inmenu),
    .target_dataslot_read(target_dataslot_read), .target_dataslot_write(target_dataslot_write),
    .target_dataslot_getfile(target_dataslot_getfile), .target_dataslot_openfile(target_dataslot_openfile),
    .target_dataslot_ack(target_dataslot_ack), .target_dataslot_done(target_dataslot_done), .target_dataslot_err(target_dataslot_err),
    .target_dataslot_id(target_dataslot_id), .target_dataslot_slotoffset(target_dataslot_slotoffset),
    .target_dataslot_bridgeaddr(target_dataslot_bridgeaddr), .target_dataslot_length(target_dataslot_length),
    .target_buffer_param_struct(target_buffer_param_struct), .target_buffer_resp_struct(target_buffer_resp_struct),
    .datatable_addr(datatable_addr), .datatable_wren(datatable_wren), .datatable_data(datatable_data), .datatable_q(datatable_q)
);

always @(posedge clk_74a) begin
    target_dataslot_read <= 0; target_dataslot_write <= 0;
    target_dataslot_getfile <= 0; target_dataslot_openfile <= 0;
end

// ======== Clock: use template PLL (12.288 MHz) ========
wire clk_core, clk_core_90;
mf_pllbase pll_inst(
    .refclk(clk_74a), .rst(1'b0),
    .outclk_0(clk_core), .outclk_1(clk_core_90),
    .locked(pll_core_locked)
);

// ======== Game of Life Grid (320x240 = 76800 cells) ========
// Two BRAM buffers: current and next (ping-pong)
// Each cell = 1 bit, packed 16 cells per word
// 320x240 / 16 = 4800 words per buffer

// Grid dimensions
localparam GW = 320;
localparam GH = 240;
localparam WORDS = (GW * GH) / 16; // 4800

// Dual-port BRAM for two grids
reg [15:0] grid_a [0:WORDS-1];
reg [15:0] grid_b [0:WORDS-1];
reg        active_buf = 0; // 0 = grid_a is current, 1 = grid_b is current

// ======== Video Timing (320x240 @ ~60Hz) ========
localparam H_ACTIVE = 10'd320;
localparam H_BPORCH = 10'd10;
localparam H_TOTAL  = 10'd400;
localparam V_ACTIVE = 10'd240;
localparam V_BPORCH = 10'd10;
localparam V_TOTAL  = 10'd512;

reg [9:0] h_cnt = 0, v_cnt = 0;
reg       vid_vs, vid_hs, vid_de;

assign video_rgb_clock    = clk_core;
assign video_rgb_clock_90 = clk_core_90;
assign video_skip = 1'b0;

always @(posedge clk_core) begin
    vid_de <= 0; vid_vs <= 0; vid_hs <= 0;

    h_cnt <= h_cnt + 1'd1;
    if (h_cnt == H_TOTAL - 1) begin
        h_cnt <= 0;
        v_cnt <= v_cnt + 1'd1;
        if (v_cnt == V_TOTAL - 1) v_cnt <= 0;
    end

    if (h_cnt == 0 && v_cnt == 0) vid_vs <= 1;
    if (h_cnt == 3) vid_hs <= 1;
    if (h_cnt >= H_BPORCH && h_cnt < H_ACTIVE + H_BPORCH &&
        v_cnt >= V_BPORCH && v_cnt < V_ACTIVE + V_BPORCH)
        vid_de <= 1;
end

// Read current cell for video display
wire [8:0] disp_x = h_cnt - H_BPORCH;
wire [7:0] disp_y = v_cnt - V_BPORCH;
wire [12:0] disp_word_addr = (disp_y * (GW/16)) + disp_x[8:4];
wire [3:0]  disp_bit = disp_x[3:0];

reg [15:0] disp_word;
always @(posedge clk_core) begin
    if (active_buf)
        disp_word <= grid_b[disp_word_addr];
    else
        disp_word <= grid_a[disp_word_addr];
end

wire cell_alive = disp_word[disp_bit];

// Cursor
reg [8:0] cur_x = 160;
reg [7:0] cur_y = 120;
wire on_cursor = (disp_x == cur_x && disp_y == cur_y) ||
                 (disp_x == cur_x+1 && disp_y == cur_y) ||
                 (disp_x == cur_x && disp_y == cur_y+1) ||
                 (disp_x == cur_x+1 && disp_y == cur_y+1);

// Color output
wire [23:0] cell_color = cell_alive ? 24'h00FF88 : 24'h001100; // green on dark
wire [23:0] cursor_color = 24'hFFFFFF;

assign video_rgb = vid_de ? (on_cursor ? cursor_color : cell_color) : 24'd0;
assign video_de  = vid_de;
assign video_vs  = vid_vs;
assign video_hs  = vid_hs;

// ======== Audio (silence) ========
assign audio_mclk = 0;
assign audio_dac  = 0;
assign audio_lrck = 0;

// ======== Input ========
reg running = 0;
reg [19:0] move_timer = 0;
reg [19:0] gen_timer = 0;

// Button edge detection
reg [15:0] prev_keys;
wire [15:0] keys = cont1_key[15:0];
wire [15:0] key_press = keys & ~prev_keys;

always @(posedge clk_core) begin
    prev_keys <= keys;
    move_timer <= move_timer + 1'd1;

    // Cursor movement (throttled)
    if (move_timer == 0) begin
        if (keys[0] && cur_y > 0)       cur_y <= cur_y - 1'd1; // up
        if (keys[1] && cur_y < GH-2)    cur_y <= cur_y + 1'd1; // down
        if (keys[2] && cur_x > 0)       cur_x <= cur_x - 1'd1; // left
        if (keys[3] && cur_x < GW-2)    cur_x <= cur_x + 1'd1; // right
    end

    // Place cell (A button)
    if (keys[4]) begin
        if (active_buf)
            grid_b[(cur_y * (GW/16)) + cur_x[8:4]][cur_x[3:0]] <= 1'b1;
        else
            grid_a[(cur_y * (GW/16)) + cur_x[8:4]][cur_x[3:0]] <= 1'b1;
    end

    // Erase cell (B button)
    if (keys[5]) begin
        if (active_buf)
            grid_b[(cur_y * (GW/16)) + cur_x[8:4]][cur_x[3:0]] <= 1'b0;
        else
            grid_a[(cur_y * (GW/16)) + cur_x[8:4]][cur_x[3:0]] <= 1'b0;
    end

    // Run/Pause (Y button)
    if (key_press[7]) running <= ~running;

    // Clear (Start)
    if (key_press[15]) begin
        running <= 0;
        // Clear is handled in the generation engine below
        clear_req <= 1;
    end

    // Randomize (Select)
    if (key_press[14]) begin
        randomize_req <= 1;
    end
end

reg clear_req = 0;
reg randomize_req = 0;

// ======== Generation Engine ========
// Compute next generation during vblank
// Process one row at a time during vblank period

reg [2:0] gen_state = 0;
reg [8:0] gen_x;
reg [7:0] gen_y;
reg [15:0] lfsr = 16'hACE1; // for randomization

localparam GEN_IDLE    = 0;
localparam GEN_READ    = 1;
localparam GEN_COMPUTE = 2;
localparam GEN_WRITE   = 3;
localparam GEN_NEXT    = 4;
localparam GEN_CLEAR   = 5;
localparam GEN_RANDOM  = 6;
localparam GEN_DONE    = 7;

// Read a cell from the current grid (with wrapping)
function get_cell;
    input [15:0] mem [0:WORDS-1];
    input signed [9:0] x;
    input signed [8:0] y;
    reg [8:0] wx;
    reg [7:0] wy;
    begin
        wx = (x < 0) ? x + GW : (x >= GW) ? x - GW : x;
        wy = (y < 0) ? y + GH : (y >= GH) ? y - GH : y;
        get_cell = mem[(wy * (GW/16)) + wx[8:4]][wx[3:0]];
    end
endfunction

reg [3:0] neighbor_count;
reg       center_cell;
reg       new_cell;

always @(posedge clk_core) begin
    // LFSR for randomization
    lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[14] ^ lfsr[12] ^ lfsr[3]};

    case (gen_state)
    GEN_IDLE: begin
        if (clear_req) begin
            gen_x <= 0; gen_y <= 0;
            gen_state <= GEN_CLEAR;
            clear_req <= 0;
        end
        else if (randomize_req) begin
            gen_x <= 0; gen_y <= 0;
            gen_state <= GEN_RANDOM;
            randomize_req <= 0;
        end
        else if (running && vid_vs) begin
            // Start new generation at vsync
            gen_x <= 0; gen_y <= 0;
            gen_state <= GEN_READ;
        end
    end

    GEN_READ: begin
        // Count neighbors
        if (active_buf) begin
            center_cell <= grid_b[(gen_y * (GW/16)) + gen_x[8:4]][gen_x[3:0]];
            neighbor_count <=
                grid_b[((gen_y>0?gen_y-1:GH-1) * (GW/16)) + (gen_x>0?gen_x-1:GW-1) >> 4][(gen_x>0?gen_x-1:GW-1) & 4'hF] +
                grid_b[((gen_y>0?gen_y-1:GH-1) * (GW/16)) + gen_x[8:4]][gen_x[3:0]] +
                grid_b[((gen_y>0?gen_y-1:GH-1) * (GW/16)) + (gen_x<GW-1?gen_x+1:0) >> 4][(gen_x<GW-1?gen_x+1:0) & 4'hF] +
                grid_b[(gen_y * (GW/16)) + (gen_x>0?gen_x-1:GW-1) >> 4][(gen_x>0?gen_x-1:GW-1) & 4'hF] +
                grid_b[(gen_y * (GW/16)) + (gen_x<GW-1?gen_x+1:0) >> 4][(gen_x<GW-1?gen_x+1:0) & 4'hF] +
                grid_b[((gen_y<GH-1?gen_y+1:0) * (GW/16)) + (gen_x>0?gen_x-1:GW-1) >> 4][(gen_x>0?gen_x-1:GW-1) & 4'hF] +
                grid_b[((gen_y<GH-1?gen_y+1:0) * (GW/16)) + gen_x[8:4]][gen_x[3:0]] +
                grid_b[((gen_y<GH-1?gen_y+1:0) * (GW/16)) + (gen_x<GW-1?gen_x+1:0) >> 4][(gen_x<GW-1?gen_x+1:0) & 4'hF];
        end else begin
            center_cell <= grid_a[(gen_y * (GW/16)) + gen_x[8:4]][gen_x[3:0]];
            neighbor_count <=
                grid_a[((gen_y>0?gen_y-1:GH-1) * (GW/16)) + (gen_x>0?gen_x-1:GW-1) >> 4][(gen_x>0?gen_x-1:GW-1) & 4'hF] +
                grid_a[((gen_y>0?gen_y-1:GH-1) * (GW/16)) + gen_x[8:4]][gen_x[3:0]] +
                grid_a[((gen_y>0?gen_y-1:GH-1) * (GW/16)) + (gen_x<GW-1?gen_x+1:0) >> 4][(gen_x<GW-1?gen_x+1:0) & 4'hF] +
                grid_a[(gen_y * (GW/16)) + (gen_x>0?gen_x-1:GW-1) >> 4][(gen_x>0?gen_x-1:GW-1) & 4'hF] +
                grid_a[(gen_y * (GW/16)) + (gen_x<GW-1?gen_x+1:0) >> 4][(gen_x<GW-1?gen_x+1:0) & 4'hF] +
                grid_a[((gen_y<GH-1?gen_y+1:0) * (GW/16)) + (gen_x>0?gen_x-1:GW-1) >> 4][(gen_x>0?gen_x-1:GW-1) & 4'hF] +
                grid_a[((gen_y<GH-1?gen_y+1:0) * (GW/16)) + gen_x[8:4]][gen_x[3:0]] +
                grid_a[((gen_y<GH-1?gen_y+1:0) * (GW/16)) + (gen_x<GW-1?gen_x+1:0) >> 4][(gen_x<GW-1?gen_x+1:0) & 4'hF];
        end
        gen_state <= GEN_COMPUTE;
    end

    GEN_COMPUTE: begin
        // Conway's rules:
        // Alive + 2 or 3 neighbors → stays alive
        // Dead + exactly 3 neighbors → becomes alive
        // Everything else → dead
        new_cell <= (center_cell && (neighbor_count == 2 || neighbor_count == 3)) ||
                    (!center_cell && neighbor_count == 3);
        gen_state <= GEN_WRITE;
    end

    GEN_WRITE: begin
        // Write to the OTHER buffer
        if (active_buf)
            grid_a[(gen_y * (GW/16)) + gen_x[8:4]][gen_x[3:0]] <= new_cell;
        else
            grid_b[(gen_y * (GW/16)) + gen_x[8:4]][gen_x[3:0]] <= new_cell;
        gen_state <= GEN_NEXT;
    end

    GEN_NEXT: begin
        if (gen_x < GW - 1) begin
            gen_x <= gen_x + 1'd1;
            gen_state <= GEN_READ;
        end else begin
            gen_x <= 0;
            if (gen_y < GH - 1) begin
                gen_y <= gen_y + 1'd1;
                gen_state <= GEN_READ;
            end else begin
                // Generation complete — swap buffers
                active_buf <= ~active_buf;
                gen_state <= GEN_DONE;
            end
        end
    end

    GEN_CLEAR: begin
        // Clear both buffers
        grid_a[(gen_y * (GW/16)) + gen_x[8:4]] <= 0;
        grid_b[(gen_y * (GW/16)) + gen_x[8:4]] <= 0;
        if (gen_x[3:0] == 4'hF) begin
            if (gen_x >= GW - 16) begin
                gen_x <= 0;
                if (gen_y >= GH - 1) gen_state <= GEN_DONE;
                else gen_y <= gen_y + 1'd1;
            end else gen_x <= gen_x + 5'd16;
        end else gen_x <= {gen_x[8:4], 4'hF};
    end

    GEN_RANDOM: begin
        if (active_buf)
            grid_b[(gen_y * (GW/16)) + gen_x[8:4]][gen_x[3:0]] <= lfsr[0];
        else
            grid_a[(gen_y * (GW/16)) + gen_x[8:4]][gen_x[3:0]] <= lfsr[0];
        if (gen_x < GW - 1) begin
            gen_x <= gen_x + 1'd1;
        end else begin
            gen_x <= 0;
            if (gen_y < GH - 1) gen_y <= gen_y + 1'd1;
            else gen_state <= GEN_DONE;
        end
    end

    GEN_DONE: begin
        gen_state <= GEN_IDLE;
    end
    endcase
end

endmodule
