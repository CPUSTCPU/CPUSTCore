package CPUSTC.utils

import chisel3._
import chiseltest._
import org.scalatest.flatspec.AnyFlatSpec

class ClusterFreeIndexQueueSpec extends AnyFlatSpec with ChiselScalatestTester {
  for ((size, external) <- Seq((9, false), (6, true))) {
    it should s"preserve index order across stalls, issue and recovery for $size entries" in {
      test(new ClusterFreeIndexQueue(size, 3, external, !external))
        .withAnnotations(Seq(VerilatorBackendAnnotation)) { dut =>
        val rng = new scala.util.Random(100 + size)
        val all = (0 until size).toList
        def mask(xs: Iterable[Int]): Int = xs.foldLeft(0)((m, i) => m | (1 << i))
        var fifo = all
        var returning = List.empty[Option[Int]]
        var pending = List.empty[Int]
        var busy = List.empty[Int]
        dut.reset.poke(true.B)
        dut.clock.step(2)
        dut.reset.poke(false.B)
        for (cycle <- 0 until 2500) {
          val flush = cycle % 127 == 126
          val ready = returning.flatten ++ fifo
          val count = if (cycle % 127 < 4) 3 else rng.nextInt(4)
          val fire = !flush && count <= ready.size && (cycle % 127 < 4 || rng.nextBoolean())
          val shuffled = rng.shuffle(busy)
          val normal = shuffled.take(if (cycle % 127 < 4) 0 else rng.nextInt(if (external) 3 else 4))
          val killed = shuffled.drop(normal.size).take(rng.nextInt(4))
          val lanes = rng.shuffle(normal.map(i => Option(i)).padTo(3, None))
          val io = dut.io
          io.flush.poke(flush.B)
          io.allocCount.poke(count.U)
          io.allocate.poke(fire.B)
          io.registeredReturnCount.poke(returning.flatten.size.U)
          io.normalReleaseMask.poke(mask(normal).U)
          io.releaseMask.poke(mask(killed).U)
          for (i <- 0 until 3) {
            io.fastReleaseOH(i).poke(mask(lanes(i).toList).U)
            io.registeredReturnOH(i).poke(mask(returning.lift(i).flatten.toList).U)
          }
          io.freeCount.expect(ready.size.U)
          io.canAllocate.expect((count <= ready.size).B)
          io.allocatedMask.expect(mask(busy).U)
          io.pendingReleaseMask.expect(mask(pending).U)
          for (i <- 0 until 3) io.allocOH(i).expect(mask(ready.slice(i, i+1)).U)
          dut.clock.step()
          val n = if (fire) count else 0
          val spills = returning.flatten.drop(n)
          val (drain, rest) = pending.splitAt(3 - spills.size)
          fifo = if (flush) all else fifo.drop((n - returning.flatten.size).max(0)) ++ spills ++ drain
          busy = if (flush) Nil else (busy.diff(normal ++ killed) ++ ready.take(n))
          pending = if (flush) Nil else (rest ++ killed).sorted
          returning = if (flush) Nil else lanes
        }
      }
    }
  }
}
