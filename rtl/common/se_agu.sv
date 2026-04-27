// se_agu.sv — Version 1 (3-term, fix 4)
// Purely combinational. Supports up to 3 dimensions.
//
// fetch_addr = base_addr
//            + idx0 * stride[0]   (dim-0: column, always active)
//            + idx1          * stride[1]   (dim-1: row,    active when dim >= 2)
//            + idx2          * stride[2]   (dim-2: outer,  active when dim >= 3)
//
// When dim < 2, stride[1] is 0 and idx1 is 0, so term1 = 0 with no logic cost.
// When dim < 3, stride[2] is 0 and idx2 is 0, so term2 = 0 with no logic cost.
// Callers should still zero unused strides in the descriptor to be safe.
//
// 48-bit signed intermediates prevent overflow on signed stride multiplication.
// idx0 is cast to signed before multiply to handle negative stride[0].

`timescale 1ns/1ps
import se_pkg::*;

module se_agu (
  input  logic [31:0]        base_addr,
  input  logic signed [31:0] stride0,
  input  logic signed [31:0] stride1,
  input  logic signed [31:0] stride2,
  input  logic [31:0]        idx0,  // dim-0 column index
  input  logic [31:0]        idx1,           // dim-1 row index
  input  logic [31:0]        idx2,           // dim-2 outer index

  output logic [31:0]        fetch_addr
);

  logic signed [47:0] term0;
  logic signed [47:0] term1;
  logic signed [47:0] term2;

  always_comb begin
    term0      = 48'(signed'(idx0)) * 48'(stride0);
    term1      = 48'(signed'(idx1))          * 48'(stride1);
    term2      = 48'(signed'(idx2))          * 48'(stride2);
    fetch_addr = base_addr + 32'(term0 + term1 + term2);
  end

endmodule
