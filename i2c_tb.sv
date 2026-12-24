
`timescale 1ns/1ps

// i2c_tb.sv : interfaces + slave model + UVM package (compile before tb_top.sv)

`include "uvm_macros.svh"



interface i2c_cmd_if (input logic clk, input logic rst_n);
  logic       cmd_valid, cmd_ready;
  logic       cmd_start, cmd_write, cmd_read, cmd_stop, rd_nack;
  logic [7:0] tx_data;
  logic       rsp_valid;
  logic [7:0] rx_data;
  logic       ack_err, busy;

  clocking drv_cb @(posedge clk);
    default input #1step output #1;
    output cmd_valid, cmd_start, cmd_write, cmd_read, cmd_stop, rd_nack, tx_data;
    input  cmd_ready, rsp_valid, rx_data, ack_err, busy;
  endclocking

  clocking mon_cb @(posedge clk);
    default input #1step;
    input cmd_valid, cmd_ready, cmd_start, cmd_write, cmd_read, cmd_stop,
          rd_nack, tx_data, rsp_valid, rx_data, ack_err, busy;
  endclocking

  
  // ---------------- SVA ----------------
  
  a_valid_stable : assert property (@(posedge clk) disable iff (!rst_n)
                     (cmd_valid && !cmd_ready) |=> cmd_valid);
  a_no_wr_rd     : assert property (@(posedge clk) disable iff (!rst_n)
                     cmd_valid |-> !(cmd_write && cmd_read));
  a_busy_after_hs: assert property (@(posedge clk) disable iff (!rst_n)
                     (cmd_valid && cmd_ready) |=> busy);
  a_rsp_idle     : assert property (@(posedge clk) disable iff (!rst_n)
                     rsp_valid |-> cmd_ready);
  a_rsp_pulse    : assert property (@(posedge clk) disable iff (!rst_n)
                     rsp_valid |=> !rsp_valid);
endinterface


// Passive view of the I2C bus

interface i2c_bus_if (input logic clk, input wire scl, input wire sda);
endinterface

//------------------------------- SLAVE MODEL --------------------------------
// Behavioural I2C slave: 256-byte register file with auto-incrementing pointer....

    
module i2c_slave_model #(
  parameter logic [6:0] ADDR       = 7'h50,
  parameter int         STRETCH_NS = 0
)(
  input logic rst_n,
  inout tri1  scl,
  inout tri1  sda
);
  logic       sda_low = 1'b0, scl_low = 1'b0;
  assign sda = sda_low ? 1'b0 : 1'bz;
  assign scl = scl_low ? 1'b0 : 1'bz;

  logic [7:0] mem [0:255];
  logic [7:0] ptr;
  bit         got_start;

  task automatic maybe_stretch();
    if (STRETCH_NS > 0) begin scl_low = 1'b1; #(STRETCH_NS); scl_low = 1'b0; end
  endtask

  task automatic recv_byte(output logic [7:0] b);
    for (int i = 7; i >= 0; i--) begin
      @(posedge scl); b[i] = sda;
      @(negedge scl);
    end
    maybe_stretch();
  endtask
  

  // call right after a falling SCL edge; releases after the ACK clock
  
  task automatic send_ack();
    sda_low = 1'b1;
    @(posedge scl); @(negedge scl);
    sda_low = 1'b0;
  endtask

  task automatic xfer();
    logic [7:0] b;
    logic       rw, mack;
    bit         first;
    recv_byte(b);
    if (b[7:1] !== ADDR) wait (1'b0);      // not addressed: NACK, idle until STOP/START
    rw = b[0]; first = 1'b1;
    send_ack();
    forever begin
      if (!rw) begin                        // master writes
        recv_byte(b);
        send_ack();
        if (first) begin ptr = b; first = 1'b0; end
        else       begin mem[ptr] = b; ptr = ptr + 8'd1; end
      end else begin                        // master reads
        maybe_stretch();
        b = mem[ptr];
        for (int i = 7; i >= 0; i--) begin
          sda_low = ~b[i];
          @(posedge scl); @(negedge scl);
        end
        sda_low = 1'b0;
        @(posedge scl); mack = (sda === 1'b0); @(negedge scl);
        if (!mack) wait (1'b0);             // master NACK: transfer over
        ptr = ptr + 8'd1;
      end
    end
  endtask

  initial begin
    foreach (mem[i]) mem[i] = 8'(i) ^ 8'hA5;
    ptr = 8'h00;
    @(posedge rst_n);
    forever begin
      if (!got_start) @(negedge sda iff (scl === 1'b1));   // START
      got_start = 1'b0;
      fork
        xfer();
        begin                                               // START/STOP watcher
          @(sda iff (scl === 1'b1));
          got_start = (sda === 1'b0);                       // repeated START
        end
      join_any
      disable fork;
      sda_low = 1'b0; scl_low = 1'b0;
    end
  end
endmodule


//------------------------------- UVM PACKAGE --------------------------------
// UVM environment for i2c_master
    
package i2c_pkg;
  timeunit 1ns; timeprecision 1ps;
  import uvm_pkg::*;
  `include "uvm_macros.svh"

  localparam bit [6:0] SLAVE_ADDR = 7'h50;
  function automatic bit [7:0] mem_init(int i); return 8'(i) ^ 8'hA5; endfunction

  typedef enum {B_START, B_BYTE, B_STOP} bus_kind_e;

  
  //---------------------------------------------------------------- items
  class i2c_cmd_item extends uvm_sequence_item;
    rand bit       start, write, read, stop, rd_nack;
    rand bit [7:0] tx_data;
    bit [7:0]      rx_data;      // response
    bit            ack_err;      // response
    constraint c_op { !(write && read); }
    `uvm_object_utils_begin(i2c_cmd_item)
      `uvm_field_int(start,   UVM_ALL_ON)
      `uvm_field_int(write,   UVM_ALL_ON)
      `uvm_field_int(read,    UVM_ALL_ON)
      `uvm_field_int(stop,    UVM_ALL_ON)
      `uvm_field_int(rd_nack, UVM_ALL_ON)
      `uvm_field_int(tx_data, UVM_ALL_ON)
      `uvm_field_int(rx_data, UVM_ALL_ON)
      `uvm_field_int(ack_err, UVM_ALL_ON)
    `uvm_object_utils_end
    function new(string name = "i2c_cmd_item"); super.new(name); endfunction
  endclass

  class i2c_bus_item extends uvm_sequence_item;
    bus_kind_e kind;
    bit [7:0]  data;
    bit        ack;              // 1 = ACK (SDA low in 9th clock)
    `uvm_object_utils_begin(i2c_bus_item)
      `uvm_field_enum(bus_kind_e, kind, UVM_ALL_ON)
      `uvm_field_int(data, UVM_ALL_ON)
      `uvm_field_int(ack,  UVM_ALL_ON)
    `uvm_object_utils_end
    function new(string name = "i2c_bus_item"); super.new(name); endfunction
  endclass

  typedef uvm_sequencer #(i2c_cmd_item) i2c_sequencer;

  
  //---------------------------------------------------------------- driver
  
  class i2c_driver extends uvm_driver #(i2c_cmd_item);
    `uvm_component_utils(i2c_driver)
    virtual i2c_cmd_if vif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual i2c_cmd_if)::get(this, "", "cmd_vif", vif))
        `uvm_fatal("NOVIF", "cmd_vif not set")
    endfunction

    task run_phase(uvm_phase phase);
      vif.drv_cb.cmd_valid <= 1'b0; vif.drv_cb.cmd_start <= 1'b0;
      vif.drv_cb.cmd_write <= 1'b0; vif.drv_cb.cmd_read  <= 1'b0;
      vif.drv_cb.cmd_stop  <= 1'b0; vif.drv_cb.rd_nack   <= 1'b0;
      vif.drv_cb.tx_data   <= 8'h00;
      wait (vif.rst_n === 1'b1);
      forever begin
        seq_item_port.get_next_item(req);
        drive(req);
        seq_item_port.item_done();
      end
    endtask

    task drive(i2c_cmd_item t);
      @(vif.drv_cb);
      vif.drv_cb.cmd_valid <= 1'b1;
      vif.drv_cb.cmd_start <= t.start;
      vif.drv_cb.cmd_write <= t.write;
      vif.drv_cb.cmd_read  <= t.read;
      vif.drv_cb.cmd_stop  <= t.stop;
      vif.drv_cb.rd_nack   <= t.rd_nack;
      vif.drv_cb.tx_data   <= t.tx_data;
      do @(vif.drv_cb); while (vif.drv_cb.cmd_ready !== 1'b1);   // handshake
      vif.drv_cb.cmd_valid <= 1'b0;
      do @(vif.drv_cb); while (vif.drv_cb.rsp_valid !== 1'b1);   // completion
      t.rx_data = vif.drv_cb.rx_data;
      t.ack_err = vif.drv_cb.ack_err;
    endtask
  endclass

      
  //---------------------------------------------------------------- command monitor
      
  class i2c_cmd_monitor extends uvm_monitor;
    `uvm_component_utils(i2c_cmd_monitor)
    virtual i2c_cmd_if vif;
    uvm_analysis_port #(i2c_cmd_item) ap;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      ap = new("ap", this);
      if (!uvm_config_db#(virtual i2c_cmd_if)::get(this, "", "cmd_vif", vif))
        `uvm_fatal("NOVIF", "cmd_vif not set")
    endfunction

    task run_phase(uvm_phase phase);
      i2c_cmd_item cur;
      bit pending = 1'b0;
      forever begin
        @(vif.mon_cb);
        if (!vif.rst_n) begin pending = 1'b0; continue; end
        if (pending && vif.mon_cb.rsp_valid) begin
          cur.rx_data = vif.mon_cb.rx_data;
          cur.ack_err = vif.mon_cb.ack_err;
          ap.write(cur);
          pending = 1'b0;
        end
        if (vif.mon_cb.cmd_valid && vif.mon_cb.cmd_ready) begin
          cur = i2c_cmd_item::type_id::create("mon_cmd");
          cur.start   = vif.mon_cb.cmd_start;
          cur.write   = vif.mon_cb.cmd_write;
          cur.read    = vif.mon_cb.cmd_read;
          cur.stop    = vif.mon_cb.cmd_stop;
          cur.rd_nack = vif.mon_cb.rd_nack;
          cur.tx_data = vif.mon_cb.tx_data;
          pending = 1'b1;
        end
      end
    endtask
  endclass

      
  //---------------------------------------------------------------- bus monitor
      
  class i2c_bus_monitor extends uvm_monitor;
    `uvm_component_utils(i2c_bus_monitor)
    virtual i2c_bus_if vif;
    uvm_analysis_port #(i2c_bus_item) ap;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      ap = new("ap", this);
      if (!uvm_config_db#(virtual i2c_bus_if)::get(this, "", "bus_vif", vif))
        `uvm_fatal("NOVIF", "bus_vif not set")
    endfunction

    function void emit(bus_kind_e k, bit [7:0] d = 0, bit a = 0);
      i2c_bus_item t = i2c_bus_item::type_id::create("bus_item");
      t.kind = k; t.data = d; t.ack = a;
      ap.write(t);
    endfunction

    task run_phase(uvm_phase phase);
      logic prev_scl = 1'b1, prev_sda = 1'b1;
      logic [7:0] sh = '0;
      int   nbits = 0;
      bit   in_xfer = 1'b0;
      forever begin
        @(vif.scl or vif.sda);
        if (vif.scl === 1'b1 && prev_scl === 1'b1) begin          // SDA moved while SCL high
          if (prev_sda === 1'b1 && vif.sda === 1'b0) begin
            emit(B_START); in_xfer = 1'b1; nbits = 0;
          end else if (prev_sda === 1'b0 && vif.sda === 1'b1) begin
            emit(B_STOP);  in_xfer = 1'b0; nbits = 0;
          end
        end else if (prev_scl === 1'b0 && vif.scl === 1'b1 && in_xfer) begin  // SCL rising
          if (nbits < 8) begin
            sh = {sh[6:0], vif.sda};
            nbits++;
          end else begin
            emit(B_BYTE, sh, (vif.sda === 1'b0));
            nbits = 0;
          end
        end
        prev_scl = vif.scl; prev_sda = vif.sda;
      end
    endtask
  endclass
      

  //---------------------------------------------------------------- scoreboard
      
  `uvm_analysis_imp_decl(_cmd)
  `uvm_analysis_imp_decl(_bus)

  class i2c_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(i2c_scoreboard)
    uvm_analysis_imp_cmd #(i2c_cmd_item, i2c_scoreboard) cmd_imp;
    uvm_analysis_imp_bus #(i2c_bus_item, i2c_scoreboard) bus_imp;

    i2c_bus_item bus_q[$];
    bit [7:0]    mem[256];
    bit [7:0]    ptr;
    bit          addr_phase, addressed, rw, first;
    int          n_cmd, n_err;

    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      cmd_imp = new("cmd_imp", this);
      bus_imp = new("bus_imp", this);
      foreach (mem[i]) mem[i] = mem_init(i);
      ptr = 0;
    endfunction

    function void err(string msg);
      n_err++;
      `uvm_error("SCB", msg)
    endfunction

    function void write_bus(i2c_bus_item t); bus_q.push_back(t); endfunction

    function i2c_bus_item pop_bus(bus_kind_e k);
      i2c_bus_item b;
      if (bus_q.size() == 0) begin err($sformatf("missing bus event %s", k.name())); return null; end
      b = bus_q.pop_front();
      if (b.kind != k) begin err($sformatf("bus event %s, expected %s", b.kind.name(), k.name())); return null; end
      return b;
    endfunction

    function void write_cmd(i2c_cmd_item c);
      i2c_bus_item b;
      bit          exp_ack, is_addr;
      bit [7:0]    exp_data;
      n_cmd++;

      if (c.start) begin
        void'(pop_bus(B_START));
        addr_phase = 1'b1;
      end

      if (c.write || c.read) begin
        b = pop_bus(B_BYTE);
        if (b != null) begin
          if (c.write) begin
            is_addr = addr_phase;
            if (b.data !== c.tx_data) err($sformatf("bus byte %02h != cmd tx %02h", b.data, c.tx_data));
            if (is_addr) begin
              addr_phase = 1'b0;
              addressed  = (c.tx_data[7:1] == SLAVE_ADDR);
              rw         = c.tx_data[0];
              first      = 1'b1;
            end
            exp_ack = addressed;
            if (b.ack !== exp_ack)        err($sformatf("bus ACK=%0b expected %0b (tx %02h)", b.ack, exp_ack, c.tx_data));
            if (c.ack_err !== !exp_ack)   err($sformatf("ack_err=%0b expected %0b (tx %02h)", c.ack_err, !exp_ack, c.tx_data));
            if (!is_addr && addressed && !rw) begin
              if (first) begin ptr = c.tx_data; first = 1'b0; end
              else       begin mem[ptr] = c.tx_data; ptr++; end
            end
          end else begin   // read
            exp_data = (addressed && rw) ? mem[ptr] : 8'hFF;
            if (c.rx_data !== exp_data) err($sformatf("read data %02h expected %02h (ptr %02h)", c.rx_data, exp_data, ptr));
            if (b.data    !== c.rx_data) err($sformatf("bus byte %02h != rx_data %02h", b.data, c.rx_data));
            if (b.ack     !== !c.rd_nack) err($sformatf("master ACK=%0b but rd_nack=%0b", b.ack, c.rd_nack));
            if (addressed && rw) ptr++;
          end
        end
      end

      if (c.stop) begin
        void'(pop_bus(B_STOP));
        addr_phase = 1'b0; addressed = 1'b0;
      end
    endfunction

    function void check_phase(uvm_phase phase);
      if (bus_q.size() != 0) err($sformatf("%0d unmatched bus events at end of test", bus_q.size()));
    endfunction

    function void report_phase(uvm_phase phase);
      `uvm_info("SCB", $sformatf("commands checked: %0d, errors: %0d", n_cmd, n_err), UVM_NONE)
      if (n_err == 0 && n_cmd > 0) `uvm_info("SCB", "** TEST PASSED **", UVM_NONE)
      else                         `uvm_info("SCB", "** TEST FAILED **", UVM_NONE)
    endfunction
  endclass

        
  //---------------------------------------------------------------- coverage
        
  class i2c_coverage extends uvm_subscriber #(i2c_cmd_item);
    `uvm_component_utils(i2c_coverage)
    i2c_cmd_item it;
    covergroup cg;
      option.per_instance = 1;
      cp_start : coverpoint it.start;
      cp_stop  : coverpoint it.stop;
      cp_op    : coverpoint {it.write, it.read} {
                   bins none = {2'b00}; bins wr = {2'b10}; bins rd = {2'b01};
                   illegal_bins both = {2'b11}; }
      cp_nack  : coverpoint it.rd_nack iff (it.read);
      cp_aerr  : coverpoint it.ack_err iff (it.write);
      cp_data  : coverpoint it.tx_data iff (it.write) {
                   bins zero = {8'h00}; bins ones = {8'hFF};
                   bins lo = {[8'h01:8'h7F]}; bins hi = {[8'h80:8'hFE]}; }
      x_seq    : cross cp_start, cp_op, cp_stop;
    endgroup
    function new(string name, uvm_component parent);
      super.new(name, parent);
      cg = new();
    endfunction
    function void write(i2c_cmd_item t); it = t; cg.sample(); endfunction
  endclass
      

  //---------------------------------------------------------------- agent / env
      
  class i2c_agent extends uvm_agent;
    `uvm_component_utils(i2c_agent)
    i2c_sequencer   sqr;
    i2c_driver      drv;
    i2c_cmd_monitor mon;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      sqr = i2c_sequencer::type_id::create("sqr", this);
      drv = i2c_driver::type_id::create("drv", this);
      mon = i2c_cmd_monitor::type_id::create("mon", this);
    endfunction
    function void connect_phase(uvm_phase phase);
      drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction
  endclass

  class i2c_env extends uvm_env;
    `uvm_component_utils(i2c_env)
    i2c_agent       agent;
    i2c_bus_monitor bus_mon;
    i2c_scoreboard  scb;
    i2c_coverage    cov;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      agent   = i2c_agent::type_id::create("agent", this);
      bus_mon = i2c_bus_monitor::type_id::create("bus_mon", this);
      scb     = i2c_scoreboard::type_id::create("scb", this);
      cov     = i2c_coverage::type_id::create("cov", this);
    endfunction
    function void connect_phase(uvm_phase phase);
      agent.mon.ap.connect(scb.cmd_imp);
      agent.mon.ap.connect(cov.analysis_export);
      bus_mon.ap.connect(scb.bus_imp);
    endfunction
  endclass
      

  //---------------------------------------------------------------- sequences
  class i2c_base_seq extends uvm_sequence #(i2c_cmd_item);
    `uvm_object_utils(i2c_base_seq)
    function new(string name = "i2c_base_seq"); super.new(name); endfunction
    task send(bit st, bit wr, bit rd, bit sp, bit [7:0] d = 8'h00, bit nack = 1'b0);
      i2c_cmd_item it = i2c_cmd_item::type_id::create("it");
      start_item(it);
      it.start = st; it.write = wr; it.read = rd; it.stop = sp;
      it.tx_data = d; it.rd_nack = nack;
      finish_item(it);
    endtask
  endclass

      
  // START, {addr,W}, reg, data..., STOP
  
    class i2c_write_seq extends i2c_base_seq;
    `uvm_object_utils(i2c_write_seq)
    rand bit [6:0] addr;
    rand bit [7:0] reg_addr;
    rand bit [7:0] data[$];
    constraint c_addr { soft addr == SLAVE_ADDR; }
    constraint c_size { data.size() inside {[1:8]}; }
    function new(string name = "i2c_write_seq"); super.new(name); endfunction
    task body();
      send(1, 1, 0, 0, {addr, 1'b0});
      send(0, 1, 0, 0, reg_addr);
      foreach (data[i]) send(0, 1, 0, (i == data.size()-1), data[i]);
    endtask
  endclass

      
  // START,{addr,W},reg, rSTART,{addr,R}, read n bytes (NACK + STOP on last)
  class i2c_read_seq extends i2c_base_seq;
    `uvm_object_utils(i2c_read_seq)
    rand bit [6:0] addr;
    rand bit [7:0] reg_addr;
    rand int unsigned n;
    constraint c_addr { soft addr == SLAVE_ADDR; }
    constraint c_n    { n inside {[1:8]}; }
    function new(string name = "i2c_read_seq"); super.new(name); endfunction
    task body();
      send(1, 1, 0, 0, {addr, 1'b0});
      send(0, 1, 0, 0, reg_addr);
      send(1, 1, 0, 0, {addr, 1'b1});          // repeated START
      for (int i = 0; i < n; i++)
        send(0, 0, 1, (i == n-1), 8'h00, (i == n-1));
    endtask
  endclass
      

  // address probe: START + {addr,W} + STOP (NACK when addr is wrong)
      
  class i2c_probe_seq extends i2c_base_seq;
    `uvm_object_utils(i2c_probe_seq)
    rand bit [6:0] addr;
    function new(string name = "i2c_probe_seq"); super.new(name); endfunction
    task body(); send(1, 1, 0, 1, {addr, 1'b0}); endtask
  endclass

  class i2c_random_seq extends i2c_base_seq;
    `uvm_object_utils(i2c_random_seq)
    int unsigned n_iter = 30;
    function new(string name = "i2c_random_seq"); super.new(name); endfunction
    task body();
      repeat (n_iter) begin
        randcase
          4: begin
               i2c_write_seq w = i2c_write_seq::type_id::create("w");
               if (!w.randomize()) `uvm_fatal("RND", "write_seq randomize failed")
               w.start(m_sequencer);
             end
          4: begin
               i2c_read_seq r = i2c_read_seq::type_id::create("r");
               if (!r.randomize()) `uvm_fatal("RND", "read_seq randomize failed")
               r.start(m_sequencer);
             end
          1: begin
               i2c_probe_seq p = i2c_probe_seq::type_id::create("p");
               if (!p.randomize()) `uvm_fatal("RND", "probe_seq randomize failed")
               p.start(m_sequencer);
             end
          1: begin
               i2c_write_seq w = i2c_write_seq::type_id::create("w");
               if (!w.randomize() with { addr != SLAVE_ADDR; }) `uvm_fatal("RND", "randomize failed")
               w.start(m_sequencer);
             end
        endcase
      end
    endtask
  endclass
      

  //---------------------------------------------------------------- tests
      
  class i2c_base_test extends uvm_test;
    `uvm_component_utils(i2c_base_test)
    i2c_env env;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      env = i2c_env::type_id::create("env", this);
    endfunction
    function void end_of_elaboration_phase(uvm_phase phase);
      uvm_top.print_topology();
    endfunction
  endclass
      

  // write 4 bytes, read them back
  class i2c_smoke_test extends i2c_base_test;
    `uvm_component_utils(i2c_smoke_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
      i2c_write_seq ws = i2c_write_seq::type_id::create("ws");
      i2c_read_seq  rs = i2c_read_seq::type_id::create("rs");
      phase.raise_objection(this);
      ws.addr = SLAVE_ADDR; ws.reg_addr = 8'h10; ws.data = '{8'h11, 8'h22, 8'h33, 8'h44};
      ws.start(env.agent.sqr);
      rs.addr = SLAVE_ADDR; rs.reg_addr = 8'h10; rs.n = 4;
      rs.start(env.agent.sqr);
      #2us;
      phase.drop_objection(this);
    endtask
  endclass

      
  // constrained-random mix (+N_ITER=<n>)
  
      class i2c_random_test extends i2c_base_test;
    `uvm_component_utils(i2c_random_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
      i2c_random_seq s = i2c_random_seq::type_id::create("s");
      int unsigned n;
      phase.raise_objection(this);
      if ($value$plusargs("N_ITER=%d", n)) s.n_iter = n;
      s.start(env.agent.sqr);
      #2us;
      phase.drop_objection(this);
    endtask
  endclass
      

  // wrong-address probes and transfers (NACK handling)
      
  class i2c_nack_test extends i2c_base_test;
    `uvm_component_utils(i2c_nack_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
      i2c_probe_seq p;
      i2c_read_seq  r;
      phase.raise_objection(this);
      repeat (5) begin
        p = i2c_probe_seq::type_id::create("p");
        if (!p.randomize() with { addr != SLAVE_ADDR; }) `uvm_fatal("RND", "randomize failed")
        p.start(env.agent.sqr);
      end
      r = i2c_read_seq::type_id::create("r");
      if (!r.randomize() with { addr != SLAVE_ADDR; }) `uvm_fatal("RND", "randomize failed")
      r.start(env.agent.sqr);
      p = i2c_probe_seq::type_id::create("p");
      p.addr = SLAVE_ADDR; p.start(env.agent.sqr);          // good address again
      #2us;
      phase.drop_objection(this);
    endtask
  endclass

endpackage
