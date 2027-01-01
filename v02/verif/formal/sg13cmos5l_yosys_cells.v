// Yosys-compatible functional cell models for IHP sg13cmos5l standard cells
// used in the routed BRAAVOS v0.4.1 post-layout netlist.
// Combinational cell bodies are derived verbatim from IHP sg13cmos5l_stdcell.v
// with Verilog specify/endspecify timing blocks stripped; sequential and mux
// UDP primitives are replaced with exact synthesizable Verilog equivalents and
// cross-checked exhaustively against the official PDK Verilog models.
`timescale 1ns/1ps

module ihp_mux2_yosys (output z, input a, input b, input s);
    assign z = s ? b : a;
endmodule

module ihp_mux4_yosys (output z, input a, input b, input c, input d, input s0, input s1);
    assign z = s1 ? (s0 ? d : c) : (s0 ? b : a);
endmodule

module sg13cmos5l_dfrbpq_1 (
    output reg Q,
    input CLK,
    input D,
    input RESET_B
`ifdef USE_POWER_PINS
    , inout VDD, inout VSS
`endif
);
    always @(posedge CLK or negedge RESET_B) begin
        if (!RESET_B) Q <= 1'b0;
        else Q <= D;
    end
endmodule

module sg13cmos5l_a21o_1 (X, A1, A2, B1
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
	
	output X;
	input A1, A2, B1;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function
	wire int_fwire_0;

	and (int_fwire_0, A1, A2);
	or (raw_X, int_fwire_0, B1);

	// Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_a21o_2 (X, A1, A2, B1
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output X;
	input A1, A2, B1;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	wire int_fwire_0;

	and (int_fwire_0, A1, A2);
	or (raw_X, int_fwire_0, B1);
        
	// Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_a21oi_1 (Y, A1, A2, B1
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A1, A2, B1;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0, int_fwire_1;

	and (int_fwire_0, A1, A2);
	or (int_fwire_1, int_fwire_0, B1);
	not (raw_Y, int_fwire_1);
        
	// Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_a21oi_2 (Y, A1, A2, B1
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
                      );
		
	output Y;
	input A1, A2, B1;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0, int_fwire_1;

	and (int_fwire_0, A1, A2);
	or (int_fwire_1, int_fwire_0, B1);
	not (raw_Y, int_fwire_1);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_a221oi_1 (Y, A1, A2, B1, B2, C1
		        `ifdef USE_POWER_PINS , VDD, VSS `endif);
		
	output Y;
	input A1, A2, B1, B2, C1;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0, int_fwire_1, int_fwire_2;

	and (int_fwire_0, B1, B2);
	and (int_fwire_1, A1, A2);
	or (int_fwire_2, int_fwire_1, int_fwire_0, C1);
	not (raw_Y, int_fwire_2);
        
	// Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_a22oi_1 (Y, A1, A2, B1, B2
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A1, A2, B1, B2;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0, int_fwire_1, int_fwire_2;

	and (int_fwire_0, B1, B2);
	and (int_fwire_1, A1, A2);
	or (int_fwire_2, int_fwire_1, int_fwire_0);
	not (raw_Y, int_fwire_2);
        
	// Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_and2_1 (X, A, B
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output X;
	input A, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	and (raw_X, A, B);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_and2_2 (X, A, B
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output X;
	input A, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	and (raw_X, A, B);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_and3_1 (X, A, B, C
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output X;
	input A, B, C;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	and (raw_X, A, B, C);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_and4_1 (X, A, B, C, D
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output X;
	input A, B, C, D;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	and (raw_X, A, B, C, D);

	// Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_antennanp (A
			 `ifdef USE_POWER_PINS , VDD, VSS `endif
			);
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif

        // Timing

	

endmodule

module sg13cmos5l_buf_1 (X, A
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output X;
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	buf (raw_X, A);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_buf_16 (X, A
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output X;
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	buf (raw_X, A);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_buf_2 (X, A
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output X;
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	buf (raw_X, A);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_buf_4 (X, A
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output X;
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	buf (raw_X, A);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_buf_8 (X, A
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output X;
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	buf (raw_X, A);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_decap_4 (
		       `ifdef USE_POWER_PINS VDD, VSS `endif
		      );
	
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif

        // Timing

	

endmodule

module sg13cmos5l_decap_8 (
		       `ifdef USE_POWER_PINS VDD, VSS `endif
		      );

	`ifdef USE_POWER_PINS inout VDD, VSS; `endif

        // Timing

	

endmodule

module sg13cmos5l_dlygate4sd3_1 (X, A
			     `ifdef USE_POWER_PINS , VDD, VSS `endif
			    );
		
	output X;
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	buf (raw_X, A);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_fill_1 (`ifdef USE_POWER_PINS VDD, VSS `endif);

	`ifdef USE_POWER_PINS inout VDD, VSS; `endif
 
       // Timing

	

endmodule

module sg13cmos5l_fill_2 (`ifdef USE_POWER_PINS VDD, VSS `endif);

	`ifdef USE_POWER_PINS inout VDD, VSS; `endif

        // Timing

	

endmodule

module sg13cmos5l_inv_1 (Y, A
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );

	output Y;
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	not (raw_Y, A);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_inv_2 (Y, A
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output Y;
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	not (raw_Y, A);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_inv_4 (Y, A
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output Y;
	input A;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	not (raw_Y, A);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_mux2_1 (X, A0, A1, S
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output X;
	input A0, A1, S;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	ihp_mux2_yosys u_mux2 (raw_X, A0, A1, S);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_mux2_2 (X, A0, A1, S
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output X;
	input A0, A1, S;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	ihp_mux2_yosys u_mux2 (raw_X, A0, A1, S);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_mux4_1 (X, A0, A1, A2, A3, S0, S1
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output X;
	input A0, A1, A2, A3, S0, S1;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	ihp_mux4_yosys u_mux4 (raw_X, A0, A1, A2, A3, S0, S1);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_nand2_1 (Y, A, B
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	and (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nand2_2 (Y, A, B
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	and (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nand2b_1 (Y, A_N, B
		        `ifdef USE_POWER_PINS , VDD, VSS `endif
		       );
		
	output Y;
	input A_N, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire A_N__bar, int_fwire_0;

	not (A_N__bar, A_N);
	and (int_fwire_0, A_N__bar, B);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nand2b_2 (Y, A_N, B
		        `ifdef USE_POWER_PINS , VDD, VSS `endif
		       );
		
	output Y;
	input A_N, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire A_N__bar, int_fwire_0;

	not (A_N__bar, A_N);
	and (int_fwire_0, A_N__bar, B);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nand3_1 (Y, A, B, C
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A, B, C;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	and (int_fwire_0, A, B, C);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nand3b_1 (Y, A_N, B, C
		        `ifdef USE_POWER_PINS , VDD, VSS `endif
		       );
		
	output Y;
	input A_N, B, C;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire A_N__bar, int_fwire_0;

	not (A_N__bar, A_N);
	and (int_fwire_0, A_N__bar, B, C);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nand4_1 (Y, A, B, C, D
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A, B, C, D;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	and (int_fwire_0, A, B, C, D);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nor2_1 (Y, A, B
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output Y;
	input A, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	or (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nor2_2 (Y, A, B
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output Y;
	input A, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	or (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nor2b_1 (Y, A, B_N
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A, B_N;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire B_N__bar, int_fwire_0;

	not (B_N__bar, B_N);
	or (int_fwire_0, A, B_N__bar);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nor2b_2 (Y, A, B_N
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A, B_N;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire B_N__bar, int_fwire_0;

	not (B_N__bar, B_N);
	or (int_fwire_0, A, B_N__bar);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nor3_1 (Y, A, B, C
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output Y;
	input A, B, C;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	or (int_fwire_0, A, B, C);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nor3_2 (Y, A, B, C
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output Y;
	input A, B, C;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	or (int_fwire_0, A, B, C);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nor4_1 (Y, A, B, C, D
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output Y;
	input A, B, C, D;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	or (int_fwire_0, A, B, C, D);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_nor4_2 (Y, A, B, C, D
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output Y;
	input A, B, C, D;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	or (int_fwire_0, A, B, C, D);
	not (raw_Y, int_fwire_0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_o21ai_1 (Y, A1, A2, B1
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A1, A2, B1;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0, int_fwire_1;

	or (int_fwire_0, A1, A2);
	and (int_fwire_1, int_fwire_0, B1);
	not (raw_Y, int_fwire_1);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_or2_1 (X, A, B
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output X;
	input A, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	or (raw_X, A, B);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_or3_1 (X, A, B, C
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output X;
	input A, B, C;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	or (raw_X, A, B, C);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_or4_1 (X, A, B, C, D
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output X;
	input A, B, C, D;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	or (raw_X, A, B, C, D);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

module sg13cmos5l_tiehi (L_HI
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output L_HI;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_L_HI;

	// Function

	buf (raw_L_HI, 1'b1);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign L_HI = power_good ? raw_L_HI : 1'bx;
`else
    buf (L_HI, raw_L_HI);
`endif

    

endmodule

module sg13cmos5l_tielo (L_LO
		     `ifdef USE_POWER_PINS , VDD, VSS `endif
		    );
		
	output L_LO;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_L_LO;

	// Function

	buf (raw_L_LO, 1'b0);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign L_LO = power_good ? raw_L_LO : 1'bx;
`else
    buf (L_LO, raw_L_LO);
`endif

    

endmodule

module sg13cmos5l_xnor2_1 (Y, A, B
		       `ifdef USE_POWER_PINS , VDD, VSS `endif
		      );
		
	output Y;
	input A, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_Y;

	// Function

	wire int_fwire_0;

	xor (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);
        
        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign Y = power_good ? raw_Y : 1'bx;
`else
    buf (Y, raw_Y);
`endif

    

endmodule

module sg13cmos5l_xor2_1 (X, A, B
		      `ifdef USE_POWER_PINS , VDD, VSS `endif
		     );
		
	output X;
	input A, B;
	`ifdef USE_POWER_PINS inout VDD, VSS; `endif


    // Explicit declarations before primitive instantiations (avoid implicit nets).
    wire raw_X;

	// Function

	xor (raw_X, A, B);

        // Timing

	
    // Power-aware functional output gating (enabled only with USE_POWER_PINS).
`ifdef USE_POWER_PINS
    wire power_good = (VDD === 1'b1) && (VSS === 1'b0);
    assign X = power_good ? raw_X : 1'bx;
`else
    buf (X, raw_X);
`endif

    

endmodule

