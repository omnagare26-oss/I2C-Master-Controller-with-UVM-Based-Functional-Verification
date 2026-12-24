
`timescale 1ns/1ps

// I2C Master Controller (single master, 7-bit/8-bit byte engine, clock stretch)


module i2c_master #(
  parameter int PRESCALE_W = 16
)(
  input  logic                  clk,
  input  logic                  rst_n,
  input  logic [PRESCALE_W-1:0] prescale,

  input  logic                  cmd_valid,
  output logic                  cmd_ready,
  input  logic                  cmd_start,
  input  logic                  cmd_write,
  input  logic                  cmd_read,
  input  logic                  cmd_stop,
  input  logic                  rd_nack,
  input  logic [7:0]            tx_data,

  output logic                  rsp_valid,
  output logic [7:0]            rx_data,
  output logic                  ack_err,
  output logic                  busy,

  input  logic                  scl_i,
  input  logic                  sda_i,
  output logic                  scl_oen,
  output logic                  sda_oen
);

  typedef enum logic [2:0] {S_IDLE, S_START, S_DATA, S_ACK, S_STOP, S_RSP} state_t;
  state_t state;

  logic [1:0]            phase;      // quarter-bit phase
  logic [2:0]            bit_cnt;
  logic [7:0]            tx_sh, rx_sh;
  logic                  l_start, l_write, l_read, l_stop, l_nack;
  logic [PRESCALE_W-1:0] cnt;
  logic                  scl_s1, scl_s, sda_s1, sda_s;

  assign cmd_ready = (state == S_IDLE);
  assign busy      = (state != S_IDLE);

  // 2-flop synchronisers for the bus inputs
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {scl_s1, scl_s, sda_s1, sda_s} <= 4'hF;
    else begin
      scl_s1 <= scl_i;  scl_s <= scl_s1;
      sda_s1 <= sda_i;  sda_s <= sda_s1;
    end
  end

  // Quarter-period tick; frozen while a slave stretches SCL
  
  wire stretch = scl_oen & ~scl_s;
  wire active  = (state != S_IDLE) && (state != S_RSP);
  wire tick    = active && (cnt == '0) && !stretch;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)          cnt <= '0;
    else if (!active)    cnt <= prescale;
    else if (!stretch)   cnt <= (cnt == '0) ? prescale : cnt - 1'b1;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state <= S_IDLE; phase <= '0; bit_cnt <= '0;
      tx_sh <= '0; rx_sh <= '0;
      l_start <= 0; l_write <= 0; l_read <= 0; l_stop <= 0; l_nack <= 0;
      scl_oen <= 1'b1; sda_oen <= 1'b1;
      rsp_valid <= 1'b0; rx_data <= '0; ack_err <= 1'b0;
    end else begin
      rsp_valid <= 1'b0;
      case (state)

      
        //----------------------------------------------------------------
        S_IDLE: if (cmd_valid) begin
          l_start <= cmd_start; l_write <= cmd_write; l_read <= cmd_read;
          l_stop  <= cmd_stop;  l_nack  <= rd_nack;
          tx_sh   <= tx_data;   bit_cnt <= 3'd7;  phase <= 2'd0;
          ack_err <= 1'b0;
          if      (cmd_start)               state <= S_START;
          else if (cmd_write | cmd_read)    state <= S_DATA;
          else if (cmd_stop)                state <= S_STOP;
          else                              state <= S_RSP;
        end

        
        //----------------------------------------------------------------
        // (repeated) START: SDA high, SCL high, SDA low, SCL low
        S_START: if (tick) begin
          phase <= phase + 2'd1;
          case (phase)
            2'd0: sda_oen <= 1'b1;
            2'd1: scl_oen <= 1'b1;
            2'd2: sda_oen <= 1'b0;
            2'd3: begin
              scl_oen <= 1'b0;
              state <= (l_write | l_read) ? S_DATA : (l_stop ? S_STOP : S_RSP);
            end
          endcase
        end

        
        //----------------------------------------------------------------
        // one data bit: set SDA, SCL high, sample, SCL low
        S_DATA: if (tick) begin
          phase <= phase + 2'd1;
          case (phase)
            2'd0: sda_oen <= l_read ? 1'b1 : tx_sh[7];
            2'd1: scl_oen <= 1'b1;
            2'd2: rx_sh   <= {rx_sh[6:0], sda_s};
            2'd3: begin
              scl_oen <= 1'b0;
              tx_sh   <= {tx_sh[6:0], 1'b0};
              bit_cnt <= bit_cnt - 3'd1;
              if (bit_cnt == 3'd0) state <= S_ACK;
            end
          endcase
        end

        
        //----------------------------------------------------------------
        // ACK bit: write -> release SDA & sample slave; read -> drive ACK/NACK
        S_ACK: if (tick) begin
          phase <= phase + 2'd1;
          case (phase)
            2'd0: sda_oen <= l_read ? l_nack : 1'b1;
            2'd1: scl_oen <= 1'b1;
            2'd2: if (l_write) ack_err <= sda_s;
            2'd3: begin
              scl_oen <= 1'b0;
              state   <= l_stop ? S_STOP : S_RSP;
            end
          endcase
        end

        
        //----------------------------------------------------------------
        // STOP: SDA low, SCL high, SDA high
        S_STOP: if (tick) begin
          phase <= phase + 2'd1;
          case (phase)
            2'd0: sda_oen <= 1'b0;
            2'd1: scl_oen <= 1'b1;
            2'd2: sda_oen <= 1'b1;
            2'd3: state   <= S_RSP;
          endcase
        end

        
        //----------------------------------------------------------------
        S_RSP: begin
          rsp_valid <= 1'b1;
          rx_data   <= rx_sh;
          state     <= S_IDLE;
        end
        default: state <= S_IDLE;
      endcase
    end
  end

endmodule
