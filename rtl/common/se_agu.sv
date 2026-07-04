// se_agu.sv — combinational address generation, up to 3 dimensions.
//
// fetch_addr = base_addr + idx0*stride0 + idx1*stride1 + idx2*stride2
//   dim-0 (column) is always active; dim-1 and dim-2 are active when dim >= 2
//   and dim >= 3. Unused dimensions carry a zero stride, so their term is 0.
//
// Intermediates are 48-bit signed to hold the signed stride multiplication;
// indices are cast to signed before the multiply so negative strides work.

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
