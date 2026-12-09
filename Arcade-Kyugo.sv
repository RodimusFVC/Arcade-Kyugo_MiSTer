//============================================================================
//
//  Kyugo: Kyugo / Sega arcade hardware (Gyrodine, Repulse, Star Force-era sets) for MiSTer
//  Copyright (C) 2026 Rodimus
//
//  Top level from the RodimusCoresMaster template (Konami82 / Pac-Man lineage, MikeJ / Sorgelig)
//
//  Permission is hereby granted, free of charge, to any person obtaining a
//  copy of this software and associated documentation files (the "Software"),
//  to deal in the Software without restriction, including without limitation
//  the rights to use, copy, modify, merge, publish, distribute, sublicense,
//  and/or sell copies of the Software, and to permit persons to whom the
//  Software is furnished to do so, subject to the following conditions:
//
//  The above copyright notice and this permission notice shall be included in
//  all copies or substantial portions of the Software.
//
//  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
//  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
//  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
//  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
//  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
//  FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
//  DEALINGS IN THE SOFTWARE.
//
//============================================================================

module emu
(
    `include "sys/emu_ports.vh"
);

wire         CLK_49M;                   // board master clock (CLK_SYS) and video
wire         locked;
wire [127:0] status;
wire   [1:0] buttons;
wire         forced_scandoubler;
wire  [10:0] ps2_key;

wire         ioctl_download;
wire         ioctl_upload;
wire         ioctl_upload_req;
wire   [7:0] ioctl_index;
wire         ioctl_wr;
wire  [24:0] ioctl_addr;
wire   [7:0] ioctl_dout;
wire   [7:0] ioctl_din;

wire  [15:0] joystick_0, joystick_1;

wire  [21:0] gamma_bus;
wire         direct_video;
wire         video_rotated;

wire         pause_cpu;
wire         hblank, vblank;

assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH, SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;

assign VGA_F1         = 0;
assign VGA_SCALER     = 0;
assign VGA_DISABLE    = 0;
assign FB_FORCE_BLANK = 0;
assign HDMI_FREEZE    = 0;
assign HDMI_BLACKOUT  = 0;
assign HDMI_BOB_DEINT = 0;

wire signed [15:0] audio;
assign AUDIO_L   = audio;
assign AUDIO_R   = audio;
assign AUDIO_S   = 1;
assign AUDIO_MIX = 0;

assign LED_DISK  = 0;
assign LED_POWER = 0;
assign LED_USER  = ioctl_download;
assign BUTTONS   = 0;

/////////////////////////////  Game config (MRA index 1)  /////////////////////////////

// core_config: [2:0] board variant, [3] ROT180 set (the board mirrors its scanout), [4] landscape set
reg [7:0] core_config = 8'd0;
always_ff @(posedge CLK_49M) begin
    if (ioctl_wr && ioctl_index == 8'd1)
        core_config <= ioctl_dout;
end
wire rot_flip = core_config[3];

/////////////////////////////  OSD / HPS  /////////////////////////////

wire [15:0] hs_address;
wire  [7:0] hs_data_in;
wire  [7:0] hs_data_out;
wire        hs_write_enable;
wire        hs_access_read;
wire        hs_access_write;
wire        hs_pause;
wire        hs_configured;

wire [1:0] ar = status[14:13];
wire landscape = status[12] | core_config[4];
assign VIDEO_ARX = landscape ? ((!ar) ? 12'd4 : (ar - 1'd1)) : ((!ar) ? 12'd3 : (ar - 1'd1));
assign VIDEO_ARY = landscape ? ((!ar) ? 12'd3 : 12'd0)       : ((!ar) ? 12'd4 : 12'd0);

`include "build_id.v"
localparam CONF_STR = {
	"KYUGO;;",
	"P1,Video Options;",
	"P1ODE,Aspect Ratio,Original,Full screen,[ARC1],[ARC2];",
	"P1OC,Orientation,Vert,Horz;",
	"P1OM,Flip Screen,Off,On;",
	"P1OFH,Scandoubler Fx,None,HQ2x,CRT 25%,CRT 50%,CRT 75%;",
	"-;",
	"H1OR,Autosave Hiscores,Off,On;",
	"P2,Pause Options;",
	"P2OP,Pause when OSD is open,On,Off;",
	"P2OQ,Dim video after 10s,On,Off;",
	"-;",
	"DIP;",
	"-;",
	"P3,Screen Centering;",
	"P3O36,H Center,0,-1,-2,-3,-4,-5,-6,-7,+7,+6,+5,+4,+3,+2,+1;",
	"P3O7A,V Center,0,-1,-2,-3,-4,-5,-6,-7,-8,-9,-10,-11,-12;",
	"-;",
	"R0,Reset;",
	"J1,Fire,Fire2,Start P1,Start P2,Coin,Pause;",
	"jn,A,B,Start,R,Select,L;",
	"V,v",`BUILD_DATE
};

hps_io #(.CONF_STR(CONF_STR)) hps_io
(
	.clk_sys(CLK_49M),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(gamma_bus),
	.direct_video(direct_video),
	.video_rotated(video_rotated),

	.forced_scandoubler(forced_scandoubler),

	.buttons(buttons),
	.status(status),
	.status_menumask({~hs_configured, direct_video}),

	.ioctl_download(ioctl_download),
	.ioctl_upload(ioctl_upload),
	.ioctl_upload_req(ioctl_upload_req),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_din(ioctl_din),
	.ioctl_index(ioctl_index),

	.joystick_0(joystick_0),
	.joystick_1(joystick_1),
	.ps2_key(ps2_key)
);

/////////////////////////////  Clocks / reset  /////////////////////////////

// reconfigurable PLL IP with its reconfig port held idle (no runtime retune)
wire [63:0] reconfig_to_pll;
wire [63:0] reconfig_from_pll;
pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(CLK_49M),
	.reconfig_to_pll(reconfig_to_pll),
	.reconfig_from_pll(reconfig_from_pll),
	.locked(locked)
);

wire        cfg_waitrequest;
pll_cfg pll_cfg
(
	.mgmt_clk(CLK_50M),
	.mgmt_reset(0),
	.mgmt_waitrequest(cfg_waitrequest),
	.mgmt_read(0),
	.mgmt_readdata(),
	.mgmt_write(1'b0),
	.mgmt_address(6'd0),
	.mgmt_writedata(32'd0),
	.reconfig_to_pll(reconfig_to_pll),
	.reconfig_from_pll(reconfig_from_pll)
);

wire reset = RESET | status[0] | buttons[1] | ioctl_download | ~locked;

/////////////////////////////  Controls  /////////////////////////////

// ctl_keyboard: kb [0] up [1] down [2] left [3] right [4] ctrl [5] alt [6] 1 [7] 2 [8] 5 [9] 6 [10] 9 [12] P
wire [12:0] kb;
/* verilator lint_off PINCONNECTEMPTY */
ctl_keyboard keyboard(.clk(CLK_49M), .ps2_key(ps2_key), .pause(pause_cpu), .kb(kb), .kbx());
/* verilator lint_on PINCONNECTEMPTY */

// board port bits (P1 / P2 input ports): 0 left, 1 right, 2 up, 3 down, 4 button 1, 5 button 2.
// pad bits: 0 R, 1 L, 2 D, 3 U, 4 / 5 buttons; keyboard arrows kb[0] U, [1] D, [2] L, [3] R
wire m_left1  = kb[2] | joystick_0[1];
wire m_right1 = kb[3] | joystick_0[0];
wire m_up1    = kb[0] | joystick_0[3];
wire m_down1  = kb[1] | joystick_0[2];
wire m_fire1  = kb[4] | joystick_0[4];
wire m_fire1b = kb[5] | joystick_0[5];

wire m_left2  = kb[2] | joystick_1[1];
wire m_right2 = kb[3] | joystick_1[0];
wire m_up2    = kb[0] | joystick_1[3];
wire m_down2  = kb[1] | joystick_1[2];
wire m_fire2  = kb[4] | joystick_1[4];
wire m_fire2b = kb[5] | joystick_1[5];

wire m_start1 = kb[6] | joystick_0[6];
wire m_start2 = kb[7] | joystick_0[7];
wire m_coin1  = kb[8] | joystick_0[8];
wire m_coin2  = kb[9];
wire m_pause  = kb[12] | joystick_0[9];

wire [7:0] p1_controls  = {2'b00, m_fire1b, m_fire1, m_down1, m_up1, m_right1, m_left1};
wire [7:0] p2_controls  = {2'b00, m_fire2b, m_fire2, m_down2, m_up2, m_right2, m_left2};
wire [7:0] sys_controls = {2'b00, kb[10], m_start2, m_start1, 1'b0, m_coin2, m_coin1};

reg [7:0] dip_sw[8] = '{8'hFF,8'hFF,8'hFF,8'hFF,8'hFF,8'hFF,8'hFF,8'hFF};
always @(posedge CLK_49M) begin
	if (ioctl_wr && (ioctl_index == 8'd254) && !ioctl_addr[24:3])
		dip_sw[ioctl_addr[2:0]] <= ioctl_dout;
end

/////////////////////////////  Board  /////////////////////////////

wire       hs, vs;
wire [4:0] r_out, g_out, b_out;
wire       ce_pix;

kyugo_dispatcher board
(
	.reset(~reset),
	.clk_49m(CLK_49M),
	.pause(pause_cpu),
	.rot_flip(rot_flip),
	.crt_flip(status[22]),                     // Flip Screen: the board mirrors its own scanout (XOR ROT180, the game's flip)

	.p1_controls(p1_controls),
	.p2_controls(p2_controls),
	.sys_controls(sys_controls),
	.dip_sw({dip_sw[1], dip_sw[0]}),

	.h_center(status[6:3]),
	.v_center(status[10:7]),

	.video_hsync(hs),
	.video_vsync(vs),
	.video_vblank(vblank),
	.video_hblank(hblank),
	.ce_pix(ce_pix),
	.video_r(r_out),
	.video_g(g_out),
	.video_b(b_out),

	.sound(audio),

	.ioctl_addr(ioctl_addr),
	.ioctl_wr(ioctl_wr),
	.ioctl_data(ioctl_dout),
	.ioctl_index(ioctl_index),

	.hs_address(hs_address),
	.hs_data_out(hs_data_out),
	.hs_data_in(hs_data_in),
	.hs_write(hs_write_enable)
);

hiscore #(
	.HS_ADDRESSWIDTH(16),
	.CFG_ADDRESSWIDTH(4),                     // up to 16 entries (Gyrodine has 9)
	.CFG_LENGTHWIDTH(2)
) hi (
	.*,
	.clk(CLK_49M),
	.paused(pause_cpu),
	.autosave(status[27]),
	.ram_address(hs_address),
	.data_from_ram(hs_data_out),
	.data_to_ram(hs_data_in),
	.data_from_hps(ioctl_dout),
	.data_to_hps(ioctl_din),
	.ram_write(hs_write_enable),
	.ram_intent_read(hs_access_read),
	.ram_intent_write(hs_access_write),
	.pause_cpu(hs_pause),
	.configured(hs_configured)
);

/////////////////////////////  Video  /////////////////////////////

// 5-bit gun -> 8 bits: weighted sum per bit (0x19 + 0x24 + 0x35 + 0x40 + 0x4D = 0xFF)
function automatic [7:0] gun8(input [4:0] c);
	gun8 = (c[0] ? 8'h19 : 8'h00) + (c[1] ? 8'h24 : 8'h00) + (c[2] ? 8'h35 : 8'h00) +
	       (c[3] ? 8'h40 : 8'h00) + (c[4] ? 8'h4D : 8'h00);
endfunction
wire [7:0] r = gun8(r_out);
wire [7:0] g = gun8(g_out);
wire [7:0] b = gun8(b_out);

wire [23:0] rgb_out;
pause #(8,8,8,49) pause
(
	.*,
	.clk_sys(CLK_49M),
	.user_button(m_pause),
	.pause_request(hs_pause),
	.options(~status[26:25])
);

// vertical game: the frame buffer turns it unless Orientation = Horz; ROT180 sets and Flip Screen are the board's mirror
wire rotate_ccw = 1'b1;
wire no_rotate  = status[12] | direct_video | core_config[4];
wire flip       = ~no_rotate;
screen_rotate screen_rotate(.*);

arcade_video #(288, 24) arcade_video
(
	.*,
	.clk_video(CLK_49M),
	.RGB_in(rgb_out),
	.HBlank(hblank),
	.VBlank(vblank),
	.HSync(~hs),
	.VSync(~vs),
	.fx(status[17:15])
);

endmodule
