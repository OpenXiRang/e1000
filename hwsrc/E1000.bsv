package E1000;

import ConfigReg::*;
import RegIf::*;
import E1000Regs::*;

typedef struct {
  Bool dma;
} E1000Cfg;

interface E1000Ifc#(numeric type aw, numeric type dw, numeric type ringDepth);
  interface RegIf#(aw, dw)      regs;
  interface RegManager#(32, 32) dma;
  (* always_ready *) method Bool irq;
endinterface

typedef enum { EIdle, ERdTxAddr, ERdTxData, ERdRxAddr, EWrRxData } EDmaSt deriving (Bits, Eq);

module mkE1000#(E1000Cfg cfg)(E1000Ifc#(aw, dw, ringDepth))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 9, aw), Add#(_w0, 32, dw));

  E1000RegsIfc#(aw, dw) r <- mkE1000Regs;

  Integer nRing = valueOf(ringDepth);

  Reg#(Bit#(32)) eerdR    <- mkConfigReg(0);
  Reg#(Bit#(32)) imsR[2]  <- mkCReg(2, 0);
  Reg#(Bit#(32)) icrR[2]  <- mkCReg(2, 0);
  Reg#(Bit#(32)) rxWordR  <- mkConfigReg(0);
  Reg#(Bit#(32)) txPktsR  <- mkConfigReg(0);
  Reg#(Bit#(32)) rxPktsR  <- mkConfigReg(0);
  Reg#(Bit#(32)) rdhR     <- mkConfigReg(0);
  Reg#(Bit#(32)) tdhR     <- mkConfigReg(0);
  Reg#(Bit#(32)) tdtR[2]  <- mkCReg(2, 0);
  Reg#(Bool)     rstPend[2] <- mkCReg(2, False);
  Reg#(Bool)     eerdPend[2] <- mkCReg(2, False);
  Reg#(Bit#(8))  eerdIdx[2]  <- mkCReg(2, 0);
  Reg#(Bool)     txPioP[2]   <- mkCReg(2, False);
  Reg#(Bit#(32)) txPioV[2]   <- mkCReg(2, 0);

  Wire#(Bool)            dmaRdy  <- mkDWire(False);
  Wire#(Bool)            dmaRspV <- mkDWire(False);
  Wire#(RegRsp#(32))     dmaRspX <- mkDWire(unpack(0));
  Reg#(EDmaSt)           dmaSt   <- mkConfigReg(EIdle);
  Reg#(Bool)             dmaBusy <- mkConfigReg(False);
  Reg#(Bool)             dmaSent <- mkConfigReg(False);
  Reg#(RegReq#(32, 32))  dmaReq  <- mkConfigReg(unpack(0));
  Reg#(Bit#(32))         dTxBuf  <- mkConfigReg(0);
  Reg#(Bit#(32))         dPay    <- mkConfigReg(0);
  Reg#(Bit#(32))         dRxBuf  <- mkConfigReg(0);

  Bool linkUp = (r.ctrl[6] == 1'b1);
  Bit#(32) statusVal = { 24'b0, 2'b10, 4'b0, pack(linkUp), pack(linkUp) };

  (* no_implicit_conditions, fire_when_enabled *)
  rule drive_regs;
    Bit#(16) nr16 = fromInteger(nRing);
    Bit#(32) aux = r.ral0 ^ r.rah0 ^ r.rdlen ^ r.tdlen ^ r.rdt;
    r.arch_id_in(32'h0700_0004 | (aux & 0));
    r.cap_in({ 15'b0, pack(cfg.dma), nr16 });
    r.version_in(32'h0001_0000);
    r.status_in(statusVal);
    r.eerd_val_in(eerdR);
    r.icr_in(icrR[0]);
    r.ims_rd_in(imsR[0]);
    r.rdh_in(rdhR);
    r.tdh_in(tdhR);
    r.rx_data_in(rxWordR);
    r.tx_pkts_in(txPktsR);
    r.rx_pkts_in(rxPktsR);
  endrule

  rule step_nic;
    Bit#(32) setIcr = 0;
    if (rstPend[0]) begin
      rstPend[0] <= False;
      rdhR <= 0; tdhR <= 0; rxWordR <= 0;
      if (dmaSt != EIdle && !dmaBusy) dmaSt <= EIdle;
    end else begin
      if (eerdPend[0]) begin
        eerdPend[0] <= False;
        Bit#(8) eIdx = eerdIdx[0];
        Bit#(16) ew = (eIdx == 8'h00) ? 16'h5254 : ((eIdx == 8'h01) ? 16'h0012 : 16'h3456);
        eerdR <= { ew, 16'h0010 };
      end
      if (txPioP[0]) begin
        txPioP[0] <= False;
        if (r.tctl[1] == 1'b1) begin
          txPktsR <= txPktsR + 1;
          setIcr  = setIcr | 32'h01; // TXDW
          if (r.rctl[1] == 1'b1) begin
            rxWordR <= txPioV[0];
            rxPktsR <= rxPktsR + 1;
            setIcr  = setIcr | 32'h81; // TXDW | RXT0
          end
        end
      end else if (cfg.dma && !dmaBusy) begin
        case (dmaSt)
          EIdle: if (tdhR != tdtR[0] && r.tctl[1] == 1'b1 && r.rctl[1] == 1'b1) begin
            dmaReq  <= RegReq { addr: r.tdbal + (tdhR << 3), write: False, wdata: 0, wstrb: 4'hF };
            dmaBusy <= True;
            dmaSent <= False;
            dmaSt   <= ERdTxAddr;
          end
          ERdTxData: begin
            dmaReq  <= RegReq { addr: dTxBuf, write: False, wdata: 0, wstrb: 4'hF };
            dmaBusy <= True;
            dmaSent <= False;
          end
          ERdRxAddr: begin
            dmaReq  <= RegReq { addr: r.rdbal + (rdhR << 3), write: False, wdata: 0, wstrb: 4'hF };
            dmaBusy <= True;
            dmaSent <= False;
          end
          EWrRxData: begin
            dmaReq  <= RegReq { addr: dRxBuf, write: True, wdata: dPay, wstrb: 4'hF };
            dmaBusy <= True;
            dmaSent <= False;
          end
          default: noAction;
        endcase
      end else if (cfg.dma && dmaBusy && dmaRspV) begin
        dmaBusy <= False;
        dmaSent <= False;
        case (dmaSt)
          ERdTxAddr: begin dTxBuf <= dmaRspX.rdata; dmaSt <= ERdTxData; end
          ERdTxData: begin dPay   <= dmaRspX.rdata; dmaSt <= ERdRxAddr; end
          ERdRxAddr: begin dRxBuf <= dmaRspX.rdata; dmaSt <= EWrRxData; end
          EWrRxData: begin
            rxWordR <= dPay;
            txPktsR <= txPktsR + 1;
            rxPktsR <= rxPktsR + 1;
            tdhR    <= (tdhR + 1 >= fromInteger(nRing)) ? 0 : (tdhR + 1);
            rdhR    <= (rdhR + 1 >= fromInteger(nRing)) ? 0 : (rdhR + 1);
            setIcr  = setIcr | 32'h81;
            dmaSt   <= EIdle;
          end
          default: dmaSt <= EIdle;
        endcase
      end
    end

    if (setIcr != 0) icrR[0] <= icrR[0] | setIcr;
  endrule

  rule dma_ack (cfg.dma && dmaBusy && !dmaSent && dmaRdy && !dmaRspV);
    dmaSent <= True;
  endrule

  rule catch_sw;
    Bit#(32) nxIms = imsR[1];
    if (r.ims_wr) nxIms = nxIms | r.ims_wr_val;
    if (r.imc_wr) nxIms = nxIms & ~r.imc_wr_val;
    imsR[1] <= nxIms;

    Bit#(32) nxIcr = icrR[1];
    if (r.icr_rd) nxIcr = 0;
    if (r.ics_wr) nxIcr = nxIcr | r.ics_wr_val;
    icrR[1] <= nxIcr;

    if (r.ctrl_wr && r.ctrl_wr_val[26] == 1'b1) rstPend[1] <= True;
    if (r.eerd_wr && r.eerd_wr_val[0] == 1'b1) begin eerdPend[1] <= True; eerdIdx[1] <= r.eerd_wr_val[15:8]; end
    if (r.tx_data_wr) begin txPioP[1] <= True; txPioV[1] <= r.tx_data_wr_val; end
    if (cfg.dma && r.tdt_wr) tdtR[1] <= r.tdt_wr_val;
  endrule

  interface regs = r.regs;
  interface RegManager dma;
    method Bool valid = cfg.dma && dmaBusy && !dmaSent;
    method RegReq#(32, 32) req = dmaReq;
    method Action ready(Bool v); dmaRdy._write(v); endmethod
    method Action resp(Bool v, RegRsp#(32) x);
      dmaRspV._write(v);
      dmaRspX._write(x);
    endmethod
  endinterface
  method Bool irq = ((icrR[0] & imsR[0]) != 0);
endmodule

endpackage
