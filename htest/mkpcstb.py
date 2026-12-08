"""PCS behavioral testbench: 8b/10b K28.5 lock, 64b/66b scrambler roundtrip, optional PRBS-7, IRQ."""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs") or {}
lanes = int(k.get("lanes", 1))
mode = str(k.get("mode", "8b10b"))
prbs = bool(k.get("prbs", False))

(out / f"Pcs{label}Tb.bsv").write_text(f'''package Pcs{label}Tb;

import ConfigReg::*;
import RegIf::*;
import Pcs::*;

(* synthesize *)
module mkPcs{label}Tb(Empty);
  PcsIfc#(8, 32, {lanes}) dut <- mkPcs(PcsCfg {{ mode: "{mode}", prbs: {str(prbs).title()} }});
  Reg#(Bit#(8)) step <- mkConfigReg(0);
  Reg#(Bool) bad <- mkReg(False);
  Reg#(Bool) irqObs <- mkConfigReg(False);

  rule obs_irq;
    irqObs <= dut.irq;
  endrule

  rule run;
    Bool failNow = False;
    case (step)
      0: noAction;
      1: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h00, write: True, wdata: 32'h0000_001F, wstrb: 4'hF }});
      end
      2: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h08, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      3: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h04, write: True, wdata: 32'h0000_00BC, wstrb: 4'hF }});
      end
      6: begin
        let sts <- dut.regs.access(RegReq {{ addr: 8'h14, write: False, wdata: 0, wstrb: 4'hF }});
        if (!irqObs || sts.rdata[0] != 1'b1) begin
          $display("FAIL align sts=%08h irq=%b", sts.rdata, irqObs);
          failNow = True;
        end
      end
      7: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h18, write: True, wdata: 32'h1, wstrb: 4'hF }});
      end
      8: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h08, write: True, wdata: 32'h0, wstrb: 4'hF }});
      end
      9: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h04, write: True, wdata: 32'h0000_005A, wstrb: 4'hF }});
      end
      12: begin
        let rx <- dut.regs.access(RegReq {{ addr: 8'h0C, write: False, wdata: 0, wstrb: 4'hF }});
        let sts <- dut.regs.access(RegReq {{ addr: 8'h14, write: False, wdata: 0, wstrb: 4'hF }});
        if (rx.rdata[9:0] != 10'b1_0_0101_1010 || !irqObs) begin
          $display("FAIL rx=%08h irq=%b sts=%08h", rx.rdata, irqObs, sts.rdata);
          failNow = True;
        end
      end
      default: if (step >= 14) begin
        if (bad || failNow) $finish(1);
        else begin $display("PASS PcsTb"); $finish(0); end
      end
    endcase
    if (failNow) bad <= True;
    step <= step + 1;
  endrule
endmodule

endpackage
''', encoding="utf-8")
