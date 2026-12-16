/*
 * Copyright (C) 2026 nukeykt
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 *  MPU-401 gate array
 *  Thanks:
 *      InfoSecDJ (https://infosecdj.net/):
 *          Decap and die shot
 *      AppleSauce:
 *          Sourcing the chip and sending it for decapping
 *
 */
 
module mpu401_ga
	(
	input NRESET,
	input NHCS,
	input HA0,
	output DSR,
	input [7:0] HD_i,
	output [7:0] HD_o,
	output HD_z,
	output NDSRG,
	output NDRRG,
	input FSK_IN,
	output FSK_OUT,
	output NMRES,
	output SYC_OUT,
	input SYC_IN,
	output SRCK,
	input NDNST,
	input DSRD,
	input DRRD,
	input E,
	input AS,
	input TCK,
	input MR_NW,
	input NCS2,
	input NCS1,
	output NRCS,
	input [7:0] MD_i,
	output [7:0] MD_o,
	output MD_z,
	output [7:0] MA,
	output NROE,
	output NRWE,
	input NHRD,
	input NHWR
	);
	
	wire host_write = ~(NHWR | NHCS);
	wire host_read = ~(NHRD | NHCS);
	wire host_unk = ~(NHWR | NHRD);
	
	wire [7:0] host_data_filtered = HD_i;// ~(~(~(~(HD_i & 8'hff) & 8'hff) & 8'hff) | 8'h00 | 8'h00);
	
	reg [7:0] host_command;
	reg host_address;
	reg [7:0] mcu_command;
	reg mcu_status0;
	reg mcu_status_drr;
	reg mcu_status_dsr;
	
	always @(*)
	begin
		if (host_write)
		begin
			host_command <= host_data_filtered;
			host_address <= HA0;
		end
	end
	
	wire host_read0 = host_read & ~HA0;
	
	assign HD_z = ~host_read;
	assign HD_o[0] = HA0 ? mcu_status0 : mcu_command[0];
	assign HD_o[1] = mcu_command[1];
	assign HD_o[2] = mcu_command[2];
	assign HD_o[3] = mcu_command[3];
	assign HD_o[4] = mcu_command[4];
	assign HD_o[5] = mcu_command[5];
	assign HD_o[6] = HA0 ? mcu_status_drr : mcu_command[6];
	assign HD_o[7] = HA0 ? ~mcu_status_dsr : mcu_command[7];
	
	
	wire [7:0] mcu_data_filtered = MD_i;// ~(~(~(~(MD_i & 8'hff) & 8'hff) & 8'hff) & 8'hff & 8'hff);
	
	reg [7:0] mcu_address_latch;
	
	always @(*)
	begin
		if (AS)
			mcu_address_latch <= mcu_data_filtered;
	end
	
	assign MA = mcu_address_latch;
	
	assign NRCS = NCS1 | ~NCS2;
	assign NROE = ~MR_NW | ~E;
	assign NRWE = MR_NW | ~E;
	
	wire mcu_command_address = (mcu_address_latch[7:2] == 6'b001000) & ~NCS1 & ~NCS2;
	wire mcu_command_write = mcu_command_address & ~MR_NW & E;
	wire mcu_command_read = mcu_command_address & MR_NW & E;
	
	always @(*)
	begin
		if (mcu_command_write)
		begin
			mcu_status0 <= mcu_address_latch[0];
			mcu_command <= mcu_data_filtered;
		end
	end
	
	always @(negedge mcu_command_write or posedge host_read0)
	begin
		if (host_read0)
			mcu_status_dsr <= 1'h0;
		else
			mcu_status_dsr <= 1'h1;
	end
	
	wire mcu_read0 = ~mcu_address_latch[0] & mcu_command_read;
	
	always @(negedge host_write or posedge mcu_read0)
	begin
		if (mcu_read0)
			mcu_status_drr <= 1'h0;
		else
			mcu_status_drr <= 1'h1;
	end
	
	assign DSR = mcu_status_dsr;
	assign NDSRG = ~mcu_status_dsr | DSRD;
	assign NDRRG = mcu_status_drr | DRRD;
	
	assign MD_z = ~mcu_command_read;
	assign MD_o[0] = mcu_address_latch[0] ? host_address : host_command[0];
	assign MD_o[1] = host_command[1];
	assign MD_o[2] = host_command[2];
	assign MD_o[3] = host_command[3];
	assign MD_o[4] = host_command[4];
	assign MD_o[5] = host_command[5];
	assign MD_o[6] = mcu_address_latch[0] ? mcu_status_drr : host_command[6];
	assign MD_o[7] = mcu_address_latch[0] ? ~mcu_status_dsr : host_command[7];
	
	assign NMRES = NRESET;

	wire reset = ~NRESET;
	reg e_div2;
	reg e_div4;
	
	always @(negedge E or posedge reset)
	begin
		if (reset)
			e_div2 <= 1'h0;
		else
			e_div2 <= ~e_div2;
	end
	
	always @(negedge e_div2 or posedge reset)
	begin
		if (reset)
			e_div4 <= 1'h0;
		else
			e_div4 <= ~e_div4;
	end
	
	reg fsk_in0;
	reg fsk_in1;
	
	always @(posedge e_div4)
	begin
		fsk_in0 <= FSK_IN;
		fsk_in1 <= fsk_in0;
	end
	
	wire fsk_sync = (fsk_in0 ^ fsk_in1) | reset;
	
	reg fsk_div2;
	reg fsk_div4;
	reg fsk_div8;
	reg fsk_div16;
	reg fsk_div32;
	reg fsk_div64;
	reg fsk_div128;
	
	always @(negedge e_div4 or posedge fsk_sync)
	begin
		if (fsk_sync)
			fsk_div2 <= 1'h0;
		else
			fsk_div2 <= ~fsk_div2;
	end
	
	always @(negedge fsk_div2 or posedge fsk_sync)
	begin
		if (fsk_sync)
			fsk_div4 <= 1'h0;
		else
			fsk_div4 <= ~fsk_div4;
	end
	
	always @(negedge fsk_div4 or posedge fsk_sync)
	begin
		if (fsk_sync)
			fsk_div8 <= 1'h0;
		else
			fsk_div8 <= ~fsk_div8;
	end
	
	wire fsk_tck = fsk_div8 | TCK;
	
	always @(posedge fsk_tck or posedge fsk_sync)
	begin
		if (fsk_sync)
			fsk_div16 <= 1'h0;
		else
			fsk_div16 <= ~fsk_div16;
	end
	
	always @(negedge fsk_div16 or posedge fsk_sync)
	begin
		if (fsk_sync)
			fsk_div32 <= 1'h0;
		else
			fsk_div32 <= ~fsk_div32;
	end
	
	always @(negedge fsk_div32 or posedge fsk_sync)
	begin
		if (fsk_sync)
			fsk_div64 <= 1'h0;
		else
			fsk_div64 <= ~fsk_div64;
	end
	
	always @(negedge fsk_div64 or posedge fsk_sync)
	begin
		if (fsk_sync)
			fsk_div128 <= 1'h0;
		else
			fsk_div128 <= ~fsk_div128;
	end
	
	reg syc_out_l;
	reg syc_out;
	
	wire syc_out_en = fsk_div128 & fsk_div16;

	always @(*)
	begin
		if (fsk_sync)
			syc_out_l <= 1'h0;
		else if (syc_out_en)
			syc_out_l <= 1'h1;
	end
	
	always @(posedge fsk_sync)
	begin
		syc_out <= syc_out_l;
	end
	
	reg clk_en;
	always @(*)
	begin
		if (reset)
			clk_en <= 1'h0;
		else if (e_div4)
			clk_en <= 1'h1;
	end
	
	assign SYC_OUT = ~(syc_out | ~clk_en);
	
	assign SRCK = ~e_div4 ^ (clk_en | host_unk);
	
	reg syc_in;
	
	always @(posedge e_div4)
	begin
		syc_in <= SYC_IN | NDNST;
	end
	
	reg syc_div2;
	reg syc_div4;
	reg syc_div8;
	reg syc_div16;
	
	reg syc_sync_l;
	
	wire syc_rst = reset | (syc_div8 & syc_sync_l);
	
	always @(posedge e_div4)
	begin
		syc_sync_l <= syc_div8 & (syc_in | syc_div16) & (~syc_in | (syc_div2 & syc_div4));
	end
	
	always @(negedge e_div4 or posedge syc_rst)
	begin
		if (syc_rst)
			syc_div2 <= 1'h0;
		else
			syc_div2 <= ~syc_div2;
	end
	
	always @(negedge syc_div2 or posedge syc_rst)
	begin
		if (syc_rst)
			syc_div4 <= 1'h0;
		else
			syc_div4 <= ~syc_div4;
	end
	
	always @(negedge syc_div4 or posedge syc_rst)
	begin
		if (syc_rst)
			syc_div8 <= 1'h0;
		else
			syc_div8 <= ~syc_div8;
	end
	
	always @(negedge syc_div8 or posedge syc_rst)
	begin
		if (syc_rst)
			syc_div16 <= 1'h0;
		else
			syc_div16 <= ~syc_div16;
	end
	
	reg fsk_out_div2;
	reg fsk_out_div4;
	reg fsk_out_div8;
	
	wire fsk_out_tck = syc_sync_l | TCK;
	
	always @(posedge fsk_out_tck or posedge reset)
	begin
		if (reset)
			fsk_out_div2 <= 1'h0;
		else
			fsk_out_div2 <= ~fsk_out_div2;
	end
	
	always @(negedge fsk_out_div2 or posedge reset)
	begin
		if (reset)
			fsk_out_div4 <= 1'h0;
		else
			fsk_out_div4 <= ~fsk_out_div4;
	end
	
	always @(negedge fsk_out_div4 or posedge reset)
	begin
		if (reset)
			fsk_out_div8 <= 1'h0;
		else
			fsk_out_div8 <= ~fsk_out_div8;
	end
	
	assign FSK_OUT = ~fsk_out_div8;
	
endmodule
