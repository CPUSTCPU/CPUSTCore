package CPUSTC.memory.mmu

import chisel3._
import chiseltest._
import org.scalatest.flatspec.AnyFlatSpec

import CPUSTC.config.{ExpCode, MemorySystemConfig, SystemOp}

class MicroTlbConfigSpec extends AnyFlatSpec with ChiselScalatestTester {
  behavior of "optional MicroTLBs"

  private def clear(data: Data): Unit = data match {
    case value: Bool => value.poke(false.B)
    case value: UInt => value.poke(0.U)
    case fields: Record => fields.elements.values.foreach(clear)
    case values: Vec[_] => values.foreach(clear)
  }

  for (enabled <- Seq(true, false)) {
    it should s"preserve translations and cancellation with MicroTLBs enabled=$enabled" in {
      val generator = () => if (enabled) new TLB(nPorts = 3, enableMicroTlb = true)
        else new TLB(nPorts = 3)
      test(generator()) { dut =>
        assert(!MemorySystemConfig.MMU.enableMicroTlb)
        dut.io.flush.poke(false.B)
        dut.io.cancel.foreach(_.poke(false.B))
        dut.io.req.foreach { request =>
          request.valid.poke(false.B)
          clear(request.bits)
        }
        dut.io.resp.foreach(_.ready.poke(false.B))
        clear(dut.io.state)
        clear(dut.io.sysCmd.bits)
        dut.io.sysCmd.valid.poke(false.B)
        dut.io.sysResp.ready.poke(true.B)
        dut.reset.poke(true.B)
        dut.clock.step(2)
        dut.reset.poke(false.B)
        dut.io.state.crmd.pg.poke(1.U)
        dut.io.state.asid.poke(3.U)

        def waitFor(signal: Bool): Int = {
          var cycles = 0
          while (!signal.peek().litToBoolean && cycles < 40) {
            dut.clock.step()
            cycles += 1
          }
          assert(signal.peek().litToBoolean, "TLB transaction timed out")
          cycles
        }

        def writeMapping(valid: Boolean): Unit = {
          clear(dut.io.sysCmd.bits)
          dut.io.sysCmd.bits.op.poke(SystemOp.TLBWR)
          dut.io.sysCmd.bits.tlbidx.ps.poke(12.U)
          dut.io.sysCmd.bits.tlbehi.vppn.poke(2.U)
          dut.io.sysCmd.bits.asid.poke(3.U)
          for ((page, ppn) <- Seq(dut.io.sysCmd.bits.tlbelo0 -> 0x100,
              dut.io.sysCmd.bits.tlbelo1 -> 0x101)) {
            page.ppn.poke(ppn.U)
            page.mat.poke(1.U)
            page.d.poke(1.U)
            page.v.poke((if (valid) 1 else 0).U)
          }
          dut.io.sysCmd.valid.poke(true.B)
          waitFor(dut.io.sysCmd.ready)
          dut.clock.step()
          dut.io.sysCmd.valid.poke(false.B)
          waitFor(dut.io.sysResp.valid)
          dut.clock.step()
        }

        def issue(port: Int, token: Int): Unit = {
          dut.io.req(port).bits.vaddr.poke(0x4004.U)
          dut.io.req(port).bits.access.poke(if (port == 0) TLBAccess.Fetch else TLBAccess.Load)
          dut.io.req(port).bits.token.poke(token.U)
          dut.io.req(port).valid.poke(true.B)
          waitFor(dut.io.req(port).ready)
          dut.clock.step()
          dut.io.req(port).valid.poke(false.B)
        }

        def translate(port: Int, token: Int, exception: UInt = 0.U): Int = {
          issue(port, token)
          val cycles = waitFor(dut.io.resp(port).valid)
          dut.io.resp(port).bits.token.expect(token.U)
          dut.io.resp(port).bits.paddr.expect(0x100004.U)
          dut.io.resp(port).bits.exception.expect(exception)
          // Hold the response under backpressure and preserve its identity.
          dut.clock.step(2)
          dut.io.resp(port).valid.expect(true.B)
          dut.io.resp(port).bits.token.expect(token.U)
          dut.io.resp(port).ready.poke(true.B)
          dut.clock.step()
          dut.io.resp(port).ready.poke(false.B)
          cycles
        }

        writeMapping(valid = true)
        for (port <- 0 until 3) {
          val cold = translate(port, 10 + port)
          val warm = translate(port, 20 + port)
          info(s"enabled=$enabled port=$port cold_wait=$cold warm_wait=$warm")
          if (enabled) assert(warm < cold, s"port $port did not use its MicroTLB")
          else assert(warm == cold, s"port $port unexpectedly cached a translation")
        }

        // A different ASID misses both caches. Cancel it while the scanner
        // owns it, then ensure that only the replacement token can return.
        dut.io.state.asid.poke(4.U)
        issue(0, 30)
        dut.clock.step(4)
        dut.io.cancel(0).poke(true.B)
        dut.clock.step()
        dut.io.cancel(0).poke(false.B)
        dut.io.state.asid.poke(3.U)
        dut.clock.step(12)
        dut.io.resp(0).valid.expect(false.B)
        translate(0, 31)

        writeMapping(valid = false)
        translate(0, 40, ExpCode.PIF)
        translate(1, 41, ExpCode.PIL)
      }
    }
  }
}
