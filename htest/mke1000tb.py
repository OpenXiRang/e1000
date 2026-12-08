"""e1000 behavior testbench: verifies EERD EEPROM, SLU link status, PIO & DMA loopback, IMS/IMC, and read-clear ICR."""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs") or {}
depth = int(k.get("ringDepth", 8))
dma_en = bool(k.get("dma", False))

txt = f'''package E1000{label}Tb;

import ConfigReg::*;
import RegFile::*;
import RegIf::*;
import E1000::*;

(* synthesize *)
module mkE1000{label}Tb(Empty);
  E1000Ifc#(9, 32, {depth}) dut <- mkE1000(E1000Cfg {{ dma: {str(dma_en).title()} }});
  RegFile#(Bit#(7), Bit#(32)) ram <- mkRegFileFull();
  Reg#(Bit#(16)) cyc <- mkConfigReg(0);
  Reg#(Bool) bad <- mkReg(False);

  rule tick;
    cyc <= cyc + 1;
    if (cyc > 1000) begin $display("TIMEOUT"); $finish(1); end
  endrule

  rule dma_ram;
    let req = dut.dma.req;
    Bit#(7) idx = truncate(req.addr >> 2);
    Bit#(32) old = ram.sub(idx);
    Bool doInit = (cyc >= 1 && cyc <= 4);
    Bit#(7) ia = idx;
    Bit#(32) iv = req.wdata;
    case (cyc)
      1: begin ia = 7'h00; iv = 32'h0000_0100; end // TX desc0 buf=0x100
      2: begin ia = 7'h10; iv = 32'h0000_0140; end // RX desc0 buf=0x140
      3: begin ia = 7'h40; iv = 32'hFEFE_A1B2; end // TX payload @ 0x100
      4: begin ia = 7'h50; iv = 32'h0; end
    endcase
    if (doInit || (dut.dma.valid && req.write)) ram.upd(ia, iv);
    dut.dma.ready(!doInit && dut.dma.valid);
    dut.dma.resp(!doInit && dut.dma.valid, RegRsp {{ rdata: old, err: False }});
  endrule

  rule step (cyc >= 8 && cyc[1:0] == 0);
    Bool failNow = False;
    case (cyc >> 2)
      2: begin
        let x <- dut.regs.access(RegReq {{ addr: 9'h1F4, write: False, wdata: 0, wstrb: 4'hF }});
        if (x.rdata != 32'h0700_0004) begin $display("FAIL arch_id=%08h", x.rdata); failNow = True; end
      end
      3: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h000, write: True, wdata: 32'h40, wstrb: 4'hF }}); // SLU=1
      end
      4: begin
        let s <- dut.regs.access(RegReq {{ addr: 9'h008, write: False, wdata: 0, wstrb: 4'hF }});
        if (s.rdata[1] != 1'b1) begin $display("FAIL STATUS=%08h", s.rdata); failNow = True; end
      end
      5: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h014, write: True, wdata: 32'h0001, wstrb: 4'hF }}); // EERD word0
      end
      7: begin
        let e <- dut.regs.access(RegReq {{ addr: 9'h018, write: False, wdata: 0, wstrb: 4'hF }});
        if (e.rdata != 32'h5254_0010) begin $display("FAIL EERD=%08h", e.rdata); failNow = True; end
      end
      8: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h0D0, write: True, wdata: 32'h81, wstrb: 4'hF }}); // IMS TXDW|RXT0
      end
      9: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h100, write: True, wdata: 32'h8002, wstrb: 4'hF }}); // RCTL EN
      end
      10: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h104, write: True, wdata: 32'h0002, wstrb: 4'hF }}); // TCTL EN
      end
      11: begin
        let _ <- dut.regs.access(RegReq {{ addr: 9'h150, write: True, wdata: 32'h1234_5678, wstrb: 4'hF }}); // PIO TX
      end
      13: begin
        let d <- dut.regs.access(RegReq {{ addr: 9'h154, write: False, wdata: 0, wstrb: 4'hF }});
        if (d.rdata != 32'h1234_5678 || !dut.irq) begin $display("FAIL PIO loopback=%08h", d.rdata); failNow = True; end
      end
      14: begin
        // Reading ICR clears interrupt cause & irq
        let icr <- dut.regs.access(RegReq {{ addr: 9'h0C0, write: False, wdata: 0, wstrb: 4'hF }});
        if (icr.rdata[7] != 1'b1) begin $display("FAIL ICR=%08h", icr.rdata); failNow = True; end
      end
      16: begin
        if (dut.irq) begin $display("FAIL ICR read-clear"); failNow = True; end
        if ({str(dma_en).title()}) begin
          let _ <- dut.regs.access(RegReq {{ addr: 9'h120, write: True, wdata: 32'h0000_0000, wstrb: 4'hF }});
        end
      end
      17: begin
        if ({str(dma_en).title()}) begin
          let _ <- dut.regs.access(RegReq {{ addr: 9'h110, write: True, wdata: 32'h0000_0040, wstrb: 4'hF }});
        end
      end
      18: begin
        if ({str(dma_en).title()}) begin
          let _ <- dut.regs.access(RegReq {{ addr: 9'h12C, write: True, wdata: 32'd1, wstrb: 4'hF }});
        end
      end
      28: begin
        if ({str(dma_en).title()}) begin
          let p <- dut.regs.access(RegReq {{ addr: 9'h164, write: False, wdata: 0, wstrb: 4'hF }});
          if (p.rdata != 2 || ram.sub(7'h50) != 32'hFEFE_A1B2) begin
            $display("FAIL DMA rx_pkts=%0d ram50=%08h", p.rdata, ram.sub(7'h50));
            failNow = True;
          end
        end
        if (bad || failNow) $finish(1);
        $display("PASS e1000");
        $finish(0);
      end
    endcase
    if (failNow) bad <= True;
  endrule
endmodule
endpackage
'''
(out / f"E1000{label}Tb.bsv").write_text(txt, encoding="utf-8")
