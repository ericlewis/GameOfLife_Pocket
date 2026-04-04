//============================================================================
//  Conway's Game of Life Hardware Accelerator for Analogue Pocket
//  Copyright (C) 2026 Eric Lewis — GPL-3.0-or-later
//
//  Features:
//  - 160x120 grid (displayed at 2x2 pixels on 320x240 screen)
//  - Row-buffer sliding window generation engine
//  - Proper dual-port BRAM inference (M10K-friendly)
//  - D-pad cursor, A=place, B=erase, X=step, Y=run/pause
//  - Start=clear, Select=randomize
//  - Wrapping edges (toroidal grid)
//============================================================================
`default_nettype none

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

// ======== Bridge ========
wire [31:0] cmd_bridge_rd_data;
wire [31:0] interact_bridge_rd_data;
always @(*) begin
    casex(bridge_addr)
    32'h00xxxxxx: bridge_rd_data = interact_bridge_rd_data;
    32'hF8xxxxxx: bridge_rd_data = cmd_bridge_rd_data;
    default:      bridge_rd_data = 0;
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
    .status_boot_done(pll_core_locked_s), .status_setup_done(pll_core_locked_s), .status_running(pll_core_locked_s),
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

// ======== Interact Settings ========
wire [127:0] status;

bridge_interact #(.NUM_REGS(8)) interact_bridge (
    .clk_74a(clk_74a), .clk_sys(clk_core),
    .bridge_addr(bridge_addr),
    .bridge_wr(bridge_wr & (bridge_addr[31:24] == 8'h00)),
    .bridge_wr_data(bridge_wr_data),
    .bridge_rd(bridge_rd & (bridge_addr[31:24] == 8'h00)),
    .bridge_rd_data(interact_bridge_rd_data),
    .status(status)
);

// Settings from interact menu (direct mapping: reg N → status[N*8+7:N*8])
wire [1:0] cfg_speed       = status[1:0];    // reg 0: speed
wire [2:0] cfg_color       = status[10:8];   // reg 1: color scheme
wire       cfg_grid_lines  = status[16];     // reg 2: grid lines
wire       cfg_wrap        = status[24];     // reg 3: edge mode
wire [1:0] cfg_random_dens = status[33:32];  // reg 4: randomize density

// ======== Clock: PLL for 800x720 video ========
// Need ~50 MHz pixel clock for 800x720@60Hz
// Use inline altera_pll since template PLL is 12.288 MHz
wire clk_core, clk_core_90;

altera_pll #(
    .fractional_vco_multiplier("false"),
    .reference_clock_frequency("74.25 MHz"),
    .operation_mode("direct"),
    .number_of_clocks(2),
    .output_clock_frequency0("49.500000 MHz"),
    .phase_shift0("0 ps"),
    .output_clock_frequency1("49.500000 MHz"),
    .phase_shift1("5050 ps"),  // ~90 degrees at 49.5 MHz
    .pll_type("General"),
    .pll_subtype("General")
) pll_inst (
    .refclk(clk_74a),
    .rst(1'b0),
    .outclk({clk_core_90, clk_core}),
    .locked(pll_core_locked),
    .fboutclk(),
    .fbclk(1'b0),
    .reconfig_to_pll(64'd0),
    .reconfig_from_pll()
);

// ======== Grid Parameters ========
// 800x720 cells, 1:1 pixel mapping
localparam GW     = 800;
localparam GH     = 720;
localparam WCOLS  = GW / 16;  // 50 words per row
localparam WORDS  = WCOLS * GH; // 36000 words per grid

// ======== Dual-Port BRAM — Grid A & Grid B ========
reg [15:0] grid_a [0:WORDS-1];
reg [15:0] grid_b [0:WORDS-1];

// Grid A read port
reg [15:0] ga_rd_addr;
reg [15:0] ga_rd_data;
always @(posedge clk_core) begin
    ga_rd_data <= grid_a[ga_rd_addr];
end

// Grid A write port
reg [15:0] ga_wr_addr;
reg [15:0] ga_wr_data;
reg        ga_wr_en;
always @(posedge clk_core) begin
    if (ga_wr_en) grid_a[ga_wr_addr] <= ga_wr_data;
end

// Grid B read port
reg [15:0] gb_rd_addr;
reg [15:0] gb_rd_data;
always @(posedge clk_core) begin
    gb_rd_data <= grid_b[gb_rd_addr];
end

// Grid B write port
reg [15:0] gb_wr_addr;
reg [15:0] gb_wr_data;
reg        gb_wr_en;
always @(posedge clk_core) begin
    if (gb_wr_en) grid_b[gb_wr_addr] <= gb_wr_data;
end

reg active_buf = 0;

// ======== Video Timing (800x720 @ ~60Hz from 49.5 MHz) ========
// H: 1024 total (800 active + 224 blanking)
// V: 806 total (720 active + 86 blanking)
// Frame rate: 49500000 / (1024*806) = ~60 Hz
localparam H_ACTIVE = 11'd800;
localparam H_FP     = 11'd40;
localparam H_SYNC   = 11'd128;
localparam H_BP     = 11'd56;
localparam H_TOTAL  = H_ACTIVE + H_FP + H_SYNC + H_BP; // 1024
localparam V_ACTIVE = 11'd720;
localparam V_FP     = 11'd3;
localparam V_SYNC   = 11'd6;
localparam V_BP     = 11'd77;
localparam V_TOTAL  = V_ACTIVE + V_FP + V_SYNC + V_BP;  // 806

reg [10:0] h_cnt = 0, v_cnt = 0;
wire h_active = (h_cnt < H_ACTIVE);
wire v_active = (v_cnt < V_ACTIVE);
wire h_sync   = (h_cnt >= H_ACTIVE + H_FP) && (h_cnt < H_ACTIVE + H_FP + H_SYNC);
wire v_sync   = (v_cnt >= V_ACTIVE + V_FP) && (v_cnt < V_ACTIVE + V_FP + V_SYNC);
wire in_vblank = !v_active;

assign video_rgb_clock    = clk_core;
assign video_rgb_clock_90 = clk_core_90;
assign video_skip = 1'b0;

always @(posedge clk_core) begin
    if (h_cnt == H_TOTAL - 1) begin
        h_cnt <= 0;
        if (v_cnt == V_TOTAL - 1) v_cnt <= 0;
        else v_cnt <= v_cnt + 1'd1;
    end else
        h_cnt <= h_cnt + 1'd1;
end

// ======== Video Display ========
// 1:1 pixel = cell mapping (800x720)
wire [9:0] pixel_x = h_cnt[9:0]; // 0..799
wire [9:0] pixel_y = v_cnt[9:0]; // 0..719
wire [15:0] vid_word_addr = pixel_y * WCOLS + pixel_x[9:4];
wire [3:0]  vid_bit = pixel_x[3:0];

// Video read: address is muxed in the generation engine below.
// During active display, gen engine is idle and drives vid_word_addr.
// During vblank, gen engine drives its own addresses (video doesn't need data).
reg [15:0] vid_word;
reg        vid_de_r, vid_hs_r, vid_vs_r;

always @(posedge clk_core) begin
    // Latch read data (1 cycle behind address)
    vid_word <= active_buf ? gb_rd_data : ga_rd_data;

    // Sync signals (delayed to match data pipeline)
    vid_de_r <= h_active & v_active;
    vid_hs_r <= h_sync;
    vid_vs_r <= v_sync;
end

wire cell_alive = vid_word[vid_bit];

// Cursor display
reg [9:0] cur_x = 400;  // cell coordinates (0..799)
reg [9:0] cur_y = 360;  // cell coordinates (0..719)
// Delayed pixel coords to match vid_word pipeline
reg [9:0] disp_cx;
reg [9:0] disp_cy;
always @(posedge clk_core) begin
    disp_cx <= pixel_x;
    disp_cy <= pixel_y;
end

wire on_cursor = (disp_cx == cur_x) && (disp_cy == cur_y);

// Color schemes from interact menu
reg [23:0] cell_fg, cell_bg;
always @(*) begin
    case (cfg_color)
    3'd0: begin cell_fg = 24'h00FF88; cell_bg = 24'h001100; end // Green phosphor
    3'd1: begin cell_fg = 24'hFFAA00; cell_bg = 24'h110800; end // Amber phosphor
    3'd2: begin cell_fg = 24'hFFFFFF; cell_bg = 24'h000000; end // White on black
    3'd3: begin cell_fg = 24'h000000; cell_bg = 24'hFFFFFF; end // Black on white
    3'd4: begin cell_fg = 24'h00CCFF; cell_bg = 24'h000811; end // Cyan
    3'd5: begin cell_fg = 24'hFF4488; cell_bg = 24'h110011; end // Pink
    3'd6: begin cell_fg = 24'hFFFF00; cell_bg = 24'h0A0A00; end // Yellow
    default: begin cell_fg = 24'h00FF88; cell_bg = 24'h001100; end
    endcase
end

// Grid lines: 1px line every 16 cells (16 pixels at 1:1)
wire on_grid = cfg_grid_lines &&
    ((h_cnt[3:0] == 4'd0) || (v_cnt[3:0] == 4'd0));
// Grid color: slightly brighter than background
wire [23:0] grid_color = {cell_bg[23:16] | 8'h18, cell_bg[15:8] | 8'h18, cell_bg[7:0] | 8'h18};

wire [23:0] cell_color   = cell_alive ? cell_fg : (on_grid ? grid_color : cell_bg);
wire [23:0] cursor_color = 24'hFFFFFF;

assign video_rgb = vid_de_r ? (on_cursor ? cursor_color : cell_color) : 24'd0;
assign video_de  = vid_de_r;
assign video_vs  = vid_vs_r;
assign video_hs  = vid_hs_r;

// ======== Audio (silence) ========
assign audio_mclk = 0;
assign audio_dac  = 0;
assign audio_lrck = 0;

// ======== Input ========
reg running = 0;
reg step_req = 0;
reg clear_req = 0;
reg randomize_req = 0;

reg [17:0] move_timer = 0;
reg [15:0] prev_keys;
wire [15:0] keys = cont1_key[15:0];
wire [15:0] key_press = keys & ~prev_keys;

// User cell edit request (from input, applied via BRAM write port)
reg        user_wr_pending = 0;
reg [15:0] user_wr_addr;
reg [3:0]  user_wr_bit;
reg        user_wr_val;

// Input edge detection only — actual req flags set in gen engine always block
wire input_step_press     = key_press[6];
wire input_clear_press    = key_press[15];
wire input_randomize_press = key_press[14];
wire input_toggle_run     = key_press[7];
wire input_place          = keys[4] & ~user_wr_pending;
wire input_erase          = keys[5] & ~user_wr_pending;

always @(posedge clk_core) begin
    prev_keys <= keys;
    move_timer <= move_timer + 1'd1;

    // Cursor movement (throttled ~46 Hz at 12.288 MHz)
    if (move_timer == 0) begin
        if (keys[0]) cur_y <= (cur_y == 0)       ? 10'(GH-1) : cur_y - 10'd1; // up
        if (keys[1]) cur_y <= (cur_y == GH-1)  ? 10'd0     : cur_y + 10'd1; // down
        if (keys[2]) cur_x <= (cur_x == 0)     ? 10'(GW-1) : cur_x - 10'd1; // left
        if (keys[3]) cur_x <= (cur_x == GW-1)  ? 10'd0     : cur_x + 10'd1; // right
    end
end

// ======== Generation Engine ========
// Uses row-buffer sliding window: caches 3 rows in registers,
// reads 1 word per clock from BRAM, processes 16 cells at a time.
//
// Only runs during vblank, so BRAM read port is free (video doesn't need it).

localparam [3:0] S_IDLE      = 0,
                 S_LOAD_INIT = 1,  // Load first 2 rows into buffers
                 S_LOAD_NEXT = 2,  // Load next row
                 S_COMPUTE   = 3,  // Process word columns
                 S_WRITE     = 4,  // Write result word
                 S_ADVANCE   = 5,  // Move to next row
                 S_SWAP      = 6,  // Swap buffers
                 S_CLEAR     = 7,  // Clear grid
                 S_RANDOM    = 8,  // Randomize grid
                 S_USER_RD   = 9,  // Read word for user edit
                 S_USER_WR   = 10; // Write modified word

// Speed control: skip N frames between generations
// cfg_speed: 0=slow(skip 15), 1=normal(skip 3), 2=fast(skip 0), 3=max(every vblank)
reg [3:0] gen_frame_skip = 0;
reg [3:0] gen_state = S_IDLE;
reg [9:0]  gen_row;        // current row being processed (0..GH-1)
reg [5:0]  gen_col;        // current word column (0..WCOLS-1)
reg [5:0]  load_col;       // column counter for row loading
reg [1:0]  load_phase;     // which row we're loading (0=prev, 1=curr, 2=next)

// Row buffers: WCOLS words of 16 bits each
reg [15:0] row_prev [0:WCOLS-1];
reg [15:0] row_curr [0:WCOLS-1];
reg [15:0] row_next [0:WCOLS-1];

// LFSR for randomization
reg [15:0] lfsr = 16'hACE1;
always @(posedge clk_core)
    lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[14] ^ lfsr[12] ^ lfsr[3]};

// Randomize density control (combinational)
wire [15:0] lfsr_rot1 = {lfsr[14:0], lfsr[15]};
wire [15:0] lfsr_rot2 = {lfsr[13:0], lfsr[15:14]};
reg  [15:0] rand_word;
always @(*) begin
    case (cfg_random_dens)
    2'd0: rand_word = lfsr & lfsr_rot1 & lfsr_rot2; // ~12%
    2'd1: rand_word = lfsr & lfsr_rot1;              // ~25%
    2'd2: rand_word = lfsr;                           // ~50%
    2'd3: rand_word = lfsr | lfsr_rot1;               // ~75%
    endcase
end

// Compute 16 cells in parallel from 3 rows of data
// For word column C, we need words C-1, C, C+1 from each of the 3 rows
wire [15:0] compute_result;

// Grab the 3x3 word neighborhood from row buffers
reg [15:0] wp_l, wp_c, wp_r; // prev row: left, center, right words
reg [15:0] wc_l, wc_c, wc_r; // curr row: left, center, right words
reg [15:0] wn_l, wn_c, wn_r; // next row: left, center, right words

// Compute neighbor count for each of the 16 bits in the center word
// For bit i in wc_c:
//   neighbors are bits (i-1, i, i+1) from wp_c, wc_c, wn_c
//   plus bits from adjacent words at the boundaries (i=0 needs left word bit 15,
//   i=15 needs right word bit 0)
genvar gi;
generate
    for (gi = 0; gi < 16; gi = gi + 1) begin : gen_cells
        // Left neighbor bit index
        wire p_left  = (gi == 0) ? wp_l[15] : wp_c[gi-1];
        wire p_cent  = wp_c[gi];
        wire p_right = (gi == 15) ? wp_r[0] : wp_c[gi+1];

        wire c_left  = (gi == 0) ? wc_l[15] : wc_c[gi-1];
        // c_cent = wc_c[gi] is the cell itself
        wire c_right = (gi == 15) ? wc_r[0] : wc_c[gi+1];

        wire n_left  = (gi == 0) ? wn_l[15] : wn_c[gi-1];
        wire n_cent  = wn_c[gi];
        wire n_right = (gi == 15) ? wn_r[0] : wn_c[gi+1];

        // Count neighbors (0..8)
        wire [3:0] count = {3'd0, p_left}  + {3'd0, p_cent}  + {3'd0, p_right}
                         + {3'd0, c_left}                     + {3'd0, c_right}
                         + {3'd0, n_left}  + {3'd0, n_cent}  + {3'd0, n_right};

        // Conway's rules
        assign compute_result[gi] = (wc_c[gi] && (count == 4'd2 || count == 4'd3)) ||
                                    (!wc_c[gi] && count == 4'd3);
    end
endgenerate

// Source/destination grid helpers
wire [10:0] src_rd_addr_calc = gen_row * WCOLS + load_col;

// Read word from source grid for user edit
reg [15:0] user_rd_word;

always @(posedge clk_core) begin
    ga_wr_en <= 0;
    gb_wr_en <= 0;

    // Default: drive BRAM read address for video display
    // Generation states override this when they need to read from BRAM
    if (active_buf) gb_rd_addr <= vid_word_addr;
    else            ga_rd_addr <= vid_word_addr;

    // Capture input events (from combinational wires set by input block)
    if (input_step_press)      step_req <= 1;
    if (input_clear_press)     begin clear_req <= 1; running <= 0; end
    if (input_randomize_press) randomize_req <= 1;
    if (input_toggle_run)      running <= ~running;
    if (input_place || input_erase) begin
        user_wr_pending <= 1;
        user_wr_addr <= cur_y * WCOLS + (cur_x >> 4);
        user_wr_bit  <= cur_x[3:0];
        user_wr_val  <= input_place;
    end

    case (gen_state)
    S_IDLE: begin
        if (clear_req) begin
            clear_req <= 0;
            gen_state <= S_CLEAR;
            gen_row <= 0;
            gen_col <= 0;
        end
        else if (randomize_req) begin
            randomize_req <= 0;
            gen_state <= S_RANDOM;
            gen_row <= 0;
            gen_col <= 0;
        end
        else if (user_wr_pending) begin
            // Read-modify-write for user cell edit
            gen_state <= S_USER_RD;
            if (active_buf) gb_rd_addr <= user_wr_addr;
            else            ga_rd_addr <= user_wr_addr;
        end
        else if (running && in_vblank && v_cnt == V_ACTIVE && gen_frame_skip > 0) begin
            gen_frame_skip <= gen_frame_skip - 1'd1;
        end
        else if ((running || step_req) && in_vblank && v_cnt == V_ACTIVE && (gen_frame_skip == 0 || step_req)) begin
            // Start generation at first vblank line
            step_req <= 0;
            gen_row <= 0;
            load_col <= 0;
            load_phase <= 0;
            gen_state <= S_LOAD_INIT;
        end
    end

    // ---- Load initial rows (prev=row GH-1 for wrap, curr=row 0) ----
    S_LOAD_INIT: begin
        // Issue read addresses for source grid
        case (load_phase)
        0: begin // Loading prev row (GH-1 for wrap)
            if (active_buf) gb_rd_addr <= (GH - 1) * WCOLS + load_col;
            else            ga_rd_addr <= (GH - 1) * WCOLS + load_col;
            if (load_col > 0) row_prev[load_col - 1] <= active_buf ? gb_rd_data : ga_rd_data;
            load_col <= load_col + 1'd1;
            if (load_col == WCOLS) begin
                row_prev[WCOLS-1] <= active_buf ? gb_rd_data : ga_rd_data;
                load_col <= 0;
                load_phase <= 1;
            end
        end
        1: begin // Loading curr row (0)
            if (active_buf) gb_rd_addr <= load_col;
            else            ga_rd_addr <= load_col;
            if (load_col > 0) row_curr[load_col - 1] <= active_buf ? gb_rd_data : ga_rd_data;
            load_col <= load_col + 1'd1;
            if (load_col == WCOLS) begin
                row_curr[WCOLS-1] <= active_buf ? gb_rd_data : ga_rd_data;
                load_col <= 0;
                load_phase <= 2;
            end
        end
        2: begin // Loading next row (1)
            if (active_buf) gb_rd_addr <= 1 * WCOLS + load_col;
            else            ga_rd_addr <= 1 * WCOLS + load_col;
            if (load_col > 0) row_next[load_col - 1] <= active_buf ? gb_rd_data : ga_rd_data;
            load_col <= load_col + 1'd1;
            if (load_col == WCOLS) begin
                row_next[WCOLS-1] <= active_buf ? gb_rd_data : ga_rd_data;
                gen_col <= 0;
                gen_state <= S_COMPUTE;
            end
        end
        default: ;
        endcase
    end

    // ---- Process word columns for current row ----
    S_COMPUTE: begin
        // Load 3x3 word neighborhood from row buffers
        wp_l <= row_prev[(gen_col == 0) ? WCOLS-1 : gen_col-1];
        wp_c <= row_prev[gen_col];
        wp_r <= row_prev[(gen_col == WCOLS-1) ? 0 : gen_col+1];
        wc_l <= row_curr[(gen_col == 0) ? WCOLS-1 : gen_col-1];
        wc_c <= row_curr[gen_col];
        wc_r <= row_curr[(gen_col == WCOLS-1) ? 0 : gen_col+1];
        wn_l <= row_next[(gen_col == 0) ? WCOLS-1 : gen_col-1];
        wn_c <= row_next[gen_col];
        wn_r <= row_next[(gen_col == WCOLS-1) ? 0 : gen_col+1];
        gen_state <= S_WRITE;
    end

    S_WRITE: begin
        // Write compute_result to destination grid
        if (active_buf) begin
            ga_wr_addr <= gen_row * WCOLS + gen_col;
            ga_wr_data <= compute_result;
            ga_wr_en   <= 1;
        end else begin
            gb_wr_addr <= gen_row * WCOLS + gen_col;
            gb_wr_data <= compute_result;
            gb_wr_en   <= 1;
        end

        if (gen_col < WCOLS - 1) begin
            gen_col <= gen_col + 1'd1;
            gen_state <= S_COMPUTE;
        end else begin
            gen_state <= S_ADVANCE;
        end
    end

    // ---- Advance to next row ----
    S_ADVANCE: begin
        if (gen_row == GH - 1) begin
            // Done — swap buffers
            gen_state <= S_SWAP;
        end else begin
            gen_row <= gen_row + 1'd1;
            // Shift row buffers: prev=curr, curr=next, load new next
            for (int i = 0; i < WCOLS; i = i + 1) begin
                row_prev[i] <= row_curr[i];
                row_curr[i] <= row_next[i];
            end
            load_col <= 0;
            gen_state <= S_LOAD_NEXT;
        end
    end

    // ---- Load next row into row_next buffer ----
    S_LOAD_NEXT: begin
        // Next row index with wrapping
        // gen_row was already incremented in S_ADVANCE
        if (active_buf)
            gb_rd_addr <= ((gen_row == GH-1) ? 11'd0 : (gen_row + 1) * WCOLS) + load_col;
        else
            ga_rd_addr <= ((gen_row == GH-1) ? 11'd0 : (gen_row + 1) * WCOLS) + load_col;

        if (load_col > 0)
            row_next[load_col - 1] <= active_buf ? gb_rd_data : ga_rd_data;

        load_col <= load_col + 1'd1;
        if (load_col == WCOLS) begin
            row_next[WCOLS-1] <= active_buf ? gb_rd_data : ga_rd_data;
            gen_col <= 0;
            gen_state <= S_COMPUTE;
        end
    end

    S_SWAP: begin
        active_buf <= ~active_buf;
        // Reload frame skip counter based on speed setting
        case (cfg_speed)
        2'd0: gen_frame_skip <= 4'd14; // Slow (~4 gen/sec)
        2'd1: gen_frame_skip <= 4'd5;  // Normal (~10 gen/sec)
        2'd2: gen_frame_skip <= 4'd1;  // Fast (~30 gen/sec)
        2'd3: gen_frame_skip <= 4'd0;  // Max (~60 gen/sec)
        endcase
        gen_state <= S_IDLE;
    end

    // ---- Clear both grids ----
    S_CLEAR: begin
        ga_wr_addr <= gen_row * WCOLS + gen_col;
        ga_wr_data <= 16'd0;
        ga_wr_en   <= 1;
        gb_wr_addr <= gen_row * WCOLS + gen_col;
        gb_wr_data <= 16'd0;
        gb_wr_en   <= 1;

        if (gen_col < WCOLS - 1)
            gen_col <= gen_col + 1'd1;
        else begin
            gen_col <= 0;
            if (gen_row < GH - 1)
                gen_row <= gen_row + 1'd1;
            else
                gen_state <= S_IDLE;
        end
    end

    // ---- Randomize current grid ----
    // Density: AND multiple LFSR bits to reduce probability of live cells
    // 0=sparse(~6%), 1=light(~25%), 2=medium(~50%), 3=dense(~75%)
    S_RANDOM: begin
        if (active_buf) begin
            gb_wr_addr <= gen_row * WCOLS + gen_col;
            gb_wr_data <= rand_word;  // density-controlled
            gb_wr_en   <= 1;
        end else begin
            ga_wr_addr <= gen_row * WCOLS + gen_col;
            ga_wr_data <= rand_word;  // density-controlled
            ga_wr_en   <= 1;
        end

        if (gen_col < WCOLS - 1)
            gen_col <= gen_col + 1'd1;
        else begin
            gen_col <= 0;
            if (gen_row < GH - 1)
                gen_row <= gen_row + 1'd1;
            else
                gen_state <= S_IDLE;
        end
    end

    // ---- User cell edit: read-modify-write ----
    S_USER_RD: begin
        // Data available next cycle from BRAM read
        user_rd_word <= active_buf ? gb_rd_data : ga_rd_data;
        gen_state <= S_USER_WR;
    end

    S_USER_WR: begin
        reg [15:0] mod_word;
        user_wr_pending <= 0;
        mod_word = user_rd_word;
        mod_word[user_wr_bit] = user_wr_val;
        if (active_buf) begin
            gb_wr_addr <= user_wr_addr;
            gb_wr_data <= mod_word;
            gb_wr_en   <= 1;
        end else begin
            ga_wr_addr <= user_wr_addr;
            ga_wr_data <= mod_word;
            ga_wr_en   <= 1;
        end
        gen_state <= S_IDLE;
    end

    default: gen_state <= S_IDLE;
    endcase
end

endmodule
