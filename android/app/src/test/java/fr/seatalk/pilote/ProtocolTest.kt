package fr.seatalk.pilote

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

// The lines used here follow the exact format printed by the firmware (src/main.cpp).
class ProtocolTest {
    @Test
    fun stateLine() {
        val e = Protocol.parseLine("P AUTO 719 359 -9 1")
        assertTrue(e is Event.State)
        val s = (e as Event.State).state
        assertEquals(true, s.auto)
        assertEquals(719, s.courseX2)
        assertEquals("000", s.courseText)  // 359.5 rounded up like the head
        assertEquals(359, s.heading)
        assertEquals(-9, s.rudder)
        assertEquals(true, s.armed)
        val sb = (Protocol.parseLine("P STANDBY 0 0 9 1") as Event.State).state
        assertEquals(false, sb.auto)
        assertEquals("000", sb.courseText)
    }

    @Test
    fun tackCommandsMatchFirmware() {
        assertEquals("!TACKPORT", PilotKey.TACK_PORT.command)
        assertEquals("!TACKSTBD", PilotKey.TACK_STBD.command)
        assertTrue(
            Protocol.parseLine("# TX CONFIRMED TACK PORT: mode=AUTO course=290.5") is Event.Confirmed,
        )
    }

    @Test
    fun standbyResendLines() {
        val r = Protocol.parseLine("# TX resend STANDBY (1/3): pilot still in AUTO")
        assertTrue(r is Event.Info && r.text.startsWith(Protocol.TX_RESEND))
        assertTrue(
            Protocol.parseLine("# TX ALERT STANDBY not applied after 3 resends: PILOT STILL IN AUTO. Take the helm!")
                is Event.Alert,
        )
    }

    @Test
    fun wholeDegreesLikeTheHead() {
        // X5, 2026-12-22: course 277.5 on the bus, the ST head shows 278
        assertEquals(278, Protocol.roundHalfUp(555))
        assertEquals(277, Protocol.roundHalfUp(554))
        assertEquals(0, Protocol.roundHalfUp(719))
        assertEquals(
            "+1: mode=AUTO course=279",
            Protocol.wholeDegrees("+1: mode=AUTO course=278.5"),
        )
        assertEquals("course=188 (expected 40 to 130 deg)", Protocol.wholeDegrees("course=187.5 (expected 40 to 130 deg)"))
        assertEquals("max lateness 7us", Protocol.wholeDegrees("max lateness 7us"))
    }

    @Test
    fun alarmField() {
        // older firmware: no field
        assertEquals(emptyList<String>(), (Protocol.parseLine("P AUTO 59 359 9 1") as Event.State).state.alarms)
        assertEquals(emptyList<String>(), (Protocol.parseLine("P AUTO 59 359 9 1 -") as Event.State).state.alarms)
        // captured with the ST2000 showing DRIVE STOPPED
        assertEquals(
            listOf("DRIVE_STOPPED", "AUTO_REL?"),
            (Protocol.parseLine("P AUTO 59 359 9 1 DRIVE_STOPPED,AUTO_REL?") as Event.State).state.alarms,
        )
        val a = Protocol.parseLine("# ALARM DRIVE_STOPPED,AUTO_REL? (83=08 M=00 SS=80)")
        assertTrue(a is Event.Info && a.text.startsWith(Protocol.ALARM))
    }

    @Test
    fun badStateLinesAreIgnored() {
        assertEquals(Event.Other, Protocol.parseLine("P AUTO 720 0 0 1"))
        assertEquals(Event.Other, Protocol.parseLine("P WIND 10 0 0 1"))
        assertEquals(Event.Other, Protocol.parseLine("P AUTO 10"))
    }

    @Test
    fun txLines() {
        assertEquals(
            Event.Confirmed("+1: mode=AUTO course=0.5"),
            Protocol.parseLine("# TX CONFIRMED +1: mode=AUTO course=0.5"),
        )
        assertTrue(
            Protocol.parseLine(
                "# TX ALERT +10 without the expected effect: mode=AUTO course=359.5 (expected 9.5). Check the pilot!",
            ) is Event.Alert,
        )
        assertEquals(
            Event.Refused("pilot not in AUTO"),
            Protocol.parseLine("# TX refused (+1, command): pilot not in AUTO"),
        )
        assertEquals(
            Event.Aborted("no echo, the line does not go low (byte 0 bit 0). Check Q2 and its wiring."),
            Protocol.parseLine("# TX aborted (STANDBY): no echo, the line does not go low (byte 0 bit 0). Check Q2 and its wiring."),
        )
        assertEquals(Event.Aborted("too many failed tries"), Protocol.parseLine("# TX aborted: too many failed tries"))
        assertTrue(
            Protocol.parseLine("# TX sent 86 41 07 F8 (+1), echo OK, max lateness 7us, expected course 0.5") is Event.Sent,
        )
        val b = Protocol.parseLine("# button PRESSED -> Standby")
        assertTrue(b is Event.Info && b.text.startsWith(Protocol.BUTTON_PRESSED))
        assertTrue(Protocol.parseLine("# TX request +1 (command)") is Event.Info)
        assertEquals(Event.Other, Protocol.parseLine("D 74981 84 PILOT mode=AUTO course=359.5"))
        assertEquals(Event.Other, Protocol.parseLine("R 1234 84* 86 09"))
    }

    @Test
    fun assemblerJoinsChunks() {
        val a = LineAssembler()
        assertEquals(emptyList<String>(), a.feed("P AUTO 7".toByteArray()))
        assertEquals(listOf("P AUTO 719 359 9 1"), a.feed("19 359 9 1\n# TX".toByteArray()))
        assertEquals(listOf("# TX CONFIRMED"), a.feed(" CONFIRMED\r\n".toByteArray()))
    }
}
