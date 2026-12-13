package CPUSTC.predict

import chisel3._
import chisel3.util.RegEnable
import CPUSTC.config.Fetch.nfch
import CPUSTC.config.JumpOp.{BR, NOP}
import CPUSTC.config.Predict.BTBMini.useRamBtb

sealed trait BpuMode
object BpuMode {
    case object Static extends BpuMode
    case object D0 extends BpuMode
    case object D1 extends BpuMode
    case object D2 extends BpuMode
    case object D3 extends BpuMode
    case object L0 extends BpuMode
    case object R1 extends BpuMode
    case object N1 extends BpuMode

    def parse(mode: String): BpuMode = mode.toLowerCase(java.util.Locale.ROOT) match {
        case "static" => Static
        case "d0" => D0
        case "d1" => D1
        case "d2" => D2
        case "d3" => D3
        case "l0" => L0
        case "r1" => R1
        case "n1" => N1
        case _ => throw new IllegalArgumentException(s"Unsupported BPU mode: $mode")
    }
}

// One synchronous BTB lookup per accepted block. No speculative history,
// chooser or stack. For JIRL, including RET, use the last committed target.
class LocalBPU(useBlackBoxRam: Boolean = false) extends Module {
    require(useRamBtb)
    val io = IO(new BPUIO)
    val btbM = Module(new BTBMini(useBlackBoxRam))
    val btb = btbM.io.bpu
    val req = io.ifu.req
    req.ready := true.B
    btb.pc := req.bits.pc
    val mask = RegEnable(req.bits.mask, req.fire)
    val resp = io.ifu.resp
    resp.valid := RegNext(req.fire && (!io.ifu.kill || io.cmt.flush), false.B)
    resp.bits := 0.U.asTypeOf(resp.bits)
    resp.bits.pc := RegEnable(req.bits.pc, req.fire)
    io.ifu.auxResp := 0.U.asTypeOf(io.ifu.auxResp)
    io.pd.returnOffset := 0.U
    btbM.io.ras.returnOffset := 0.U
    for (i <- 0 until nfch) {
        val hit = mask(i) && btb.rValid(i)
        resp.bits.pretarget(i).valid := hit
        resp.bits.pretarget(i).bits := btb.jumpTgt(i)
        resp.bits.btbMeta(i).localCtr := btb.meta(i).localCtr
        resp.bits.taken(i) := hit && (!btb.rawIsConditional(i) || btb.rawLocalCtrMsb(i))
        // Unconditional B and ordinary JIRL share BR in the training format.
        val kind = Mux(!btb.rawIsConditional(i) && btb.rawPredType(i) === BR,
            NOP, btb.rawPredType(i))
        resp.bits.predType(i) := Mux(hit, kind, NOP)
    }

    // FTQ serializes CFIs but trains all four banks once on the first transfer.
    val train = io.cmt.train
    train.ready := btb.initDone
    val capture = train.fire && train.bits.btb.valid
    btb.packetTrain.valid := RegNext(capture, false.B)
    btb.packetTrain.bits := RegEnable(train.bits.btb.bits, capture)
    btb.updatepc := 0.U
    btb.updatejumpTgt := 0.U
    btb.updatepredType := NOP
    btb.updatejumpEn := false.B
}
