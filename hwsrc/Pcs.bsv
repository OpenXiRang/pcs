package Pcs;

import ConfigReg::*;
import RegIf::*;
import PcsRegs::*;

typedef struct {
  String mode;
  Bool   prbs;
} PcsCfg;

interface PcsIfc#(numeric type aw, numeric type dw, numeric type lanes);
  interface RegIf#(aw, dw) regs;
  (* always_ready *) method Bool irq;
endinterface

function Bit#(10) enc8b10b(Bit#(8) d, Bool isK, Bool rd);
  Bit#(10) k285 = rd ? 10'b110000_0101 : 10'b001111_1010;
  if (isK && d == 8'hBC) return k285;
  else begin
    // Disparity-balanced byte encoding: byte + (~byte[1:0]) check nibble in 10b word
    Bit#(2) chk = ~d[1:0];
    return rd ? { ~d, chk } : { d, chk };
  end
endfunction

function Tuple3#(Bit#(8), Bool, Bool) dec8b10b(Bit#(10) s);
  if (s == 10'b001111_1010 || s == 10'b110000_0101)
    return tuple3(8'hBC, True, True);
  else begin
    Bit#(8) dPos = s[9:2];
    Bit#(8) dNeg = ~s[9:2];
    if (s[1:0] == ~dPos[1:0]) return tuple3(dPos, False, True);
    else if (s[1:0] == ~dNeg[1:0]) return tuple3(dNeg, False, True);
    else return tuple3(8'h00, False, False);
  end
endfunction

module mkPcs#(PcsCfg cfg)(PcsIfc#(aw, dw, lanes))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw), Add#(_w0, 32, dw));

  PcsRegsIfc#(aw, dw) r <- mkPcsRegs;

  Integer nLanes = valueOf(lanes);
  Bool is64 = (cfg.mode == "64b66b");

  Reg#(Bool)     rdR      <- mkConfigReg(False);
  Reg#(Bool)     alignR   <- mkConfigReg(False);
  Reg#(Bool)     rxValidR <- mkConfigReg(False);
  Reg#(Bit#(8))  rxByteR  <- mkConfigReg(0);
  Reg#(Bool)     rxKR     <- mkConfigReg(False);
  Reg#(Bit#(32)) encR     <- mkConfigReg(0);
  Reg#(Bit#(8))  rxCntR   <- mkConfigReg(0);
  Reg#(Bit#(8))  errCntR  <- mkConfigReg(0);
  Reg#(Bit#(32)) scramR   <- mkConfigReg(32'hA5A5_1234);
  Reg#(Bit#(7))  prbsR    <- mkConfigReg(7'h5B);
  Reg#(Bool)     prbsOkR  <- mkConfigReg(False);
  Reg#(Bool)     irqR     <- mkConfigReg(False);

  Reg#(Bool)     txPend[2] <- mkCReg(2, False);
  Reg#(Bit#(8))  txDatR[2] <- mkCReg(2, 0);
  Reg#(Bool)     txKFlg[2] <- mkCReg(2, False);
  Reg#(Bool)     clrPend[2] <- mkCReg(2, False);

  (* no_implicit_conditions, fire_when_enabled *)
  rule drive_regs;
    Bit#(8) ln8 = fromInteger(nLanes);
    r.arch_id_in(32'h0600_0060);
    r.cap_in({ 14'b0, pack(cfg.prbs), pack(is64), 8'b0, ln8 });
    r.version_in(32'h0001_0000);
    r.rx_data_in({ 22'b0, pack(rxValidR), pack(rxKR), rxByteR });
    r.enc_word_in(encR);
    r.link_sts_in({ 8'b0, errCntR, rxCntR, 4'b0, pack(errCntR != 0), pack(prbsOkR), pack(rdR), pack(alignR) });
  endrule

  rule step_pcs;
    if (clrPend[0]) begin
      clrPend[0] <= False;
      rxCntR   <= 0;
      errCntR  <= 0;
      rxValidR <= False;
      irqR     <= False;
    end else if (txPend[0]) begin
      txPend[0] <= False;
      Bit#(8) d = txDatR[0];
      Bool isK = txKFlg[0];
      if (!is64) begin
        Bit#(10) sym = enc8b10b(d, isK, rdR);
        rdR  <= !rdR;
        encR <= zeroExtend(sym);
        let dec = dec8b10b(sym);
        Bit#(8) outB = tpl_1(dec);
        Bool outK    = tpl_2(dec);
        Bool ok      = tpl_3(dec);
        if (outK && outB == 8'hBC) alignR <= True;
        rxByteR  <= outB;
        rxKR     <= outK;
        rxValidR <= ok;
        if (ok) rxCntR <= rxCntR + 1;
        else    errCntR <= errCntR + 1;
      end else begin
        Bit#(2) syncHdr = isK ? 2'b10 : 2'b01;
        Bit#(8) mask = scramR[7:0];
        Bit#(8) scr = d ^ mask;
        scramR <= { scramR[30:0], scramR[31] ^ scramR[22] ^ scramR[2] ^ scramR[1] };
        encR   <= { 22'b0, syncHdr, scr };
        Bit#(8) descr = scr ^ mask;
        if (syncHdr == 2'b01 || syncHdr == 2'b10) alignR <= True;
        rxByteR  <= descr;
        rxKR     <= isK;
        rxValidR <= True;
        rxCntR   <= rxCntR + 1;
      end
      if (cfg.prbs && (r.ctrl[3] == 1'b1)) begin
        Bit#(7) nxPrbs = { prbsR[5:0], prbsR[6] ^ prbsR[5] };
        prbsR   <= nxPrbs;
        prbsOkR <= (nxPrbs != 0);
      end
      irqR <= True;
    end
  endrule

  interface RegIf regs;
    method ActionValue#(RegRsp#(dw)) access(RegReq#(aw, dw) req);
      Bit#(8) a = truncate(req.addr);
      if (req.write) begin
        Bit#(32) v = truncate(req.wdata);
        if (a == 8'h04 && r.ctrl[0] == 1'b1) begin
          txPend[1] <= True;
          txDatR[1] <= v[7:0];
          txKFlg[1] <= (r.tx_k[0] == 1'b1);
        end else if (a == 8'h18 && v[0] == 1'b1) begin
          clrPend[1] <= True;
        end
      end
      let rsp <- r.regs.access(req);
      return rsp;
    endmethod
  endinterface

  method Bool irq = irqR && (r.ctrl[4] == 1'b1);
endmodule

endpackage
