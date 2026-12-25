// ============================================================================
// dma_arbiter.sv - QoS arbiter: fixed priority + anti-starvation aging + RR
//
//  * each requester carries a 2-bit priority (3 = most critical, e.g. radar)
//  * a requester that has lost 'age_thresh' arbitration rounds while waiting is
//    promoted above every static priority (effective priority 4)
//  * equal effective priorities are served round-robin
//  * arbitration happens once per burst (grant_fire), so a long low-priority
//    transfer can never block a critical sensor for more than one burst
// ============================================================================
module dma_arbiter
  import dma_pkg::*;
(
  input  logic                    clk,
  input  logic                    rst_n,
  input  logic [N_CH-1:0]         req,
  input  logic [N_CH-1:0][1:0]    prio,
  input  logic                    aging_en,
  input  logic [7:0]              age_thresh,
  input  logic                    grant_fire,    // engine accepts the grant now
  output logic                    gnt_valid,
  output logic [$clog2(N_CH)-1:0] gnt_idx,
  output logic [N_CH-1:0]         aged           // for debug / coverage
);

  logic [7:0]                age_cnt [N_CH];
  logic [$clog2(N_CH)-1:0]   rr_ptr;

  // effective priority per requester
  logic [2:0] eff [N_CH];
  always_comb begin
    for (int c = 0; c < N_CH; c++) begin
      aged[c] = aging_en && (age_cnt[c] >= age_thresh);
      eff[c]  = aged[c] ? 3'd4 : {1'b0, prio[c]};
    end
  end

  // winner selection: highest eff, ties broken by round-robin order
  always_comb begin
    logic [2:0] best;
    int         idx;
    gnt_valid = 1'b0;
    gnt_idx   = '0;
    best      = '0;
    for (int i = 0; i < N_CH; i++) begin
      idx = (int'(rr_ptr) + i) % N_CH;
      if (req[idx] && (!gnt_valid || eff[idx] > best)) begin
        gnt_valid = 1'b1;
        gnt_idx   = idx[$clog2(N_CH)-1:0];
        best      = eff[idx];
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rr_ptr <= '0;
      for (int c = 0; c < N_CH; c++) age_cnt[c] <= '0;
    end else begin
      for (int c = 0; c < N_CH; c++) begin
        if (!req[c])
          age_cnt[c] <= '0;
        else if (grant_fire) begin
          if (gnt_idx == c[$clog2(N_CH)-1:0]) age_cnt[c] <= '0;
          else if (age_cnt[c] != 8'hFF)       age_cnt[c] <= age_cnt[c] + 1'b1;
        end
      end
      if (grant_fire) rr_ptr <= (gnt_idx == N_CH-1) ? '0 : gnt_idx + 1'b1;
    end
  end

endmodule
