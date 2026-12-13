package CPUSTC.predict

import chisel3._
import chisel3.util._
import CPUSTC.config.Fetch.nfch
import CPUSTC.frontend.IFUFetchReq

class NextBlockCandidate extends Bundle {
    val slot = UInt(2.W)
    val target = UInt(32.W)
}

private[predict] class NextBlockRow extends Bundle {
    val valid = Bool()
    val tag = UInt(21.W)
    val slot = UInt(2.W)
    val target = UInt(30.W)
}

// One prediction per starting instruction. Keep the four-bank BTB's priority
// selection off the address path by selecting this candidate at retirement.
class NextBlockBPU(useBlackBoxRam: Boolean = false) extends Module {
    require(nfch == 4)
    val io = IO(new Bundle {
        val lookup = Flipped(Valid(new IFUFetchReq))
        val resp = Valid(new NextBlockCandidate)
        val train = Flipped(Valid(new BtbPacketTrain))
        val trainEntryMask = Input(UInt(nfch.W))
    })

    private def index(pc: UInt, mask: UInt): UInt = Cat(PriorityEncoder(mask), pc(10, 4))
    private val ram = Module(new BpuSdpRam((new NextBlockRow).getWidth, 512, useBlackBoxRam))
    private val clearing = RegInit(true.B)
    private val count = RegInit(0.U(9.W))
    when (clearing) {
        count := count + 1.U
        when (count.andR) { clearing := false.B }
    }

    // Read every cycle. The registered request pulse qualifies the read data
    // so an unaccepted address, including a stalled repeat, cannot redirect.
    ram.io.ren := true.B
    ram.io.raddr := index(io.lookup.bits.pc, io.lookup.bits.mask)
    private val lookupValid = RegNext(io.lookup.valid && !clearing, false.B)
    private val tag = RegNext(io.lookup.bits.pc(31, 11))
    private val row = ram.io.rdata.asTypeOf(new NextBlockRow)
    io.resp.valid := lookupValid && row.valid && row.tag === tag
    io.resp.bits.slot := row.slot
    io.resp.bits.target := Cat(row.target, 0.U(2.W))

    // Independent scrub never stalls the FTQ or the four-bank predictor.
    // A dropped training hint during scrub simply falls back to R1.
    private val capture = io.train.valid && !clearing
    private val write = RegNext(capture, false.B)
    private val packet = RegEnable(io.train.bits, capture)
    private val entryMask = RegEnable(io.trainEntryMask, capture)
    private val predicted = VecInit((0 until nfch).map { i =>
        // MSB of a saturated 3-bit counter after the packet update.
        val conditionalTaken = Mux(packet.predHit(i),
            Mux(packet.takenMask(i), packet.oldCtr(i) >= 3.U, packet.oldCtr(i) >= 5.U),
            packet.takenMask(i))
        packet.trainMask(i) && entryMask(i) && (!packet.isConditional(i) || conditionalTaken)
    }).asUInt
    private val next = Wire(new NextBlockRow)
    next.valid := !clearing && predicted.orR
    next.tag := packet.basePc(31, 11)
    next.slot := PriorityEncoder(predicted)
    next.target := packet.target(next.slot)
    ram.io.wen := clearing || write
    ram.io.waddr := Mux(clearing, count, index(packet.basePc, entryMask))
    ram.io.wdata := next.asUInt

    when (io.lookup.valid) {
        assert(io.lookup.bits.pc(3, 0) === 0.U && io.lookup.bits.mask.orR)
    }
    when (capture) {
        assert(io.trainEntryMask.orR && io.train.bits.basePc(3, 0) === 0.U)
    }
}
