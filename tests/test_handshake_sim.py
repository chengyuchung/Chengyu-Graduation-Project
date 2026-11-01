"""Regression tests for the BFSK three-way link handshake state machines.

These tests do NOT run on hardware. They drive a pure-Python mirror of the
sub-state machines implemented in:

    02_CodeProject/02_03_UnderGround/APP/app_scan/app_scan.c
    02_CodeProject/02_03_UnderGround/APP/app_scan_listen/app_scan_listen.c

The mirror reproduces the exact phase transitions, timing constants and the
resend/give-up branches, so it can verify the handshake sequencing and the
timeout logic without a target board.

Three-way handshake (ACK removed in this refactor):
    1. listen sends a 1010 waveform
    2. scan replies with ASK_FREQ_PAIR
    3. listen replies with FREQ_PAIR, then both sides go LINKED

Run directly:
    py tests/test_handshake_sim.py

Or via unittest discovery:
    py -m unittest discover -s tests -p "test_*.py"
"""

import unittest

# ---- symbol / frame timing -------------------------------------------------
BIT_PERIOD = 40
AIR_FRAME = 3540        # handshake frame, no escaping: 11 bytes = 88 bit ~ 3540ms
AIR_WORST_ESC = 5460    # worst-case escaping: 17 bytes = 136 bit = 5460ms

# ---- listen side (app_scan_listen.h) --------------------------------------
SWEEP_SESSION = 850
REPLY_DURATION = 1000
WAIT_ASK_FREQ_PAIR = 8000
RESEND_1010_MAX = 1
SEND_FP_TX_DONE = 6000

# ---- scan side (app_scan.h) -----------------------------------------------
WAIT_REPLY_TIMEOUT = 13000
TAIL_1010 = 1000
ASK_TX_DONE = 6000
PEER_REPLY = 8000
ASK_RESEND_MAX = 2

# ---- shared ---------------------------------------------------------------
SLOT_STEP = 200
NODE_ID = 2                # listen node -> slot = 2 * 200 = 400ms
DETECT_LAG = 240           # 6 toggles of 1010 x 40ms to confirm the waveform


class Air:
    """Shared scheduler of over-the-air deliveries."""

    def __init__(self):
        self.events = []

    def post(self, time, dst, kind):
        self.events.append((time, dst, kind))

    def due(self, now):
        res = [e for e in self.events if e[0] <= now]
        for e in res:
            self.events.remove(e)
        res.sort(key=lambda e: e[0])
        return res


class ListenNode:
    """NODE_SCAN_LISTEN sub-state machine (listen_phase_t)."""

    def __init__(self, air, node_id=NODE_ID):
        self.air = air
        self.node_id = node_id
        self.scan = None
        self.phase = "SWEEP"
        self.sweep_first = False
        self.start_tick = 0
        self.phase_enter = 0
        self.resend = 0
        self.wait_deadline = 0
        self.tx_active = False
        self.tx_finish = 0
        self.tx_deadline = 0
        self.event = "NONE"
        self.log = []

    def set_phase(self, now, ph):
        self.phase = ph
        self.phase_enter = now
        self.log.append((now, "LISTEN", ph))

    def on_detect(self, now):
        if self.phase == "SWEEP" and not self.sweep_first:
            self.sweep_first = True
            self.start_tick = now

    def receive(self, kind, now):
        if kind == "ASK_FREQ_PAIR" and self.phase == "WAIT_ASK_FREQ_PAIR":
            self.tx_active = True
            self.tx_finish = now + AIR_FRAME
            self.tx_deadline = now + SEND_FP_TX_DONE
            self.set_phase(now, "SEND_FREQ_PAIR")
            if self.scan is not None:
                self.air.post(now + AIR_FRAME, self.scan, "FREQ_PAIR")

    def _advance(self, now):
        p0 = self.phase
        if self.phase == "SWEEP":
            if self.sweep_first and now - self.start_tick >= SWEEP_SESSION:
                self.sweep_first = False
                self.set_phase(now, "QUIET_OBSERVE")
        elif self.phase == "QUIET_OBSERVE":
            slot = self.node_id * SLOT_STEP
            if now - self.phase_enter >= slot:
                self.set_phase(now, "SELF_REPLY")
                if self.scan is not None:
                    self.air.post(now + DETECT_LAG, self.scan, "1010")
        elif self.phase == "SELF_REPLY":
            if now - self.phase_enter >= REPLY_DURATION:
                self.wait_deadline = now + WAIT_ASK_FREQ_PAIR
                self.set_phase(now, "WAIT_ASK_FREQ_PAIR")
        elif self.phase == "WAIT_ASK_FREQ_PAIR":
            if now >= self.wait_deadline:
                if self.resend < RESEND_1010_MAX:
                    self.resend += 1
                    self.set_phase(now, "SELF_REPLY")
                    if self.scan is not None:
                        self.air.post(now + DETECT_LAG, self.scan, "1010")
                else:
                    self.resend = 0
                    self.event = "RESET_TO_SWEEP"
                    self.sweep_first = False
                    self.start_tick = 0
                    self.wait_deadline = 0
                    self.set_phase(now, "SWEEP")
        elif self.phase == "SEND_FREQ_PAIR":
            if self.tx_active and (now >= self.tx_finish or now >= self.tx_deadline):
                self.tx_active = False
                self.event = "LINKED"
                self.set_phase(now, "LINKED")
        return self.phase != p0

    def step(self, now):
        for _ in range(20):
            if not self._advance(now):
                break


class ScanNode:
    """NODE_SCAN sub-state machine (scan_phase_t)."""

    def __init__(self, air):
        self.air = air
        self.listen = None
        self.phase = "SWEEP"
        self.sweep_start = 0
        self.phase_enter = 0
        self.wait_reply_start = 0
        self.resend = 0
        self.ask_send_deadline = 0
        self.ask_sent = False
        self.tx_active = False
        self.tx_finish = 0
        self.tx_deadline = 0
        self.peer_reply_deadline = 0
        self.link_ready = False
        self.event = "NONE"
        self.log = []

    def set_phase(self, now, ph):
        self.phase = ph
        self.phase_enter = now
        self.log.append((now, "SCAN", ph))

    def enter(self, now):
        self.sweep_start = now
        self.set_phase(now, "SWEEP")

    def send_ask(self, now):
        self.ask_sent = True
        self.tx_active = True
        self.tx_finish = now + AIR_FRAME
        self.tx_deadline = now + ASK_TX_DONE
        if self.listen is not None:
            self.air.post(now + AIR_FRAME, self.listen, "ASK_FREQ_PAIR")

    def receive(self, kind, now):
        if kind == "1010" and self.phase == "WAIT_REPLY":
            self.ask_send_deadline = now + TAIL_1010
            self.ask_sent = False
            self.tx_active = False
            self.set_phase(now, "SEND_ASK_FREQ_PAIR")
        elif kind == "FREQ_PAIR" and self.phase == "WAIT_FREQ_PAIR":
            self.link_ready = True

    def _advance(self, now):
        p0 = self.phase
        did_send = False
        if self.phase == "SWEEP":
            if now - self.sweep_start >= SWEEP_SESSION:
                self.wait_reply_start = now
                self.set_phase(now, "WAIT_REPLY")
        elif self.phase == "WAIT_REPLY":
            if now - self.wait_reply_start >= WAIT_REPLY_TIMEOUT:
                self.event = "GIVEUP"
                self.set_phase(now, "GIVEUP")
        elif self.phase == "SEND_ASK_FREQ_PAIR":
            if not self.ask_sent:
                if now >= self.ask_send_deadline:
                    self.send_ask(now)
                    did_send = True
            else:
                if now >= self.tx_finish or now >= self.tx_deadline:
                    self.tx_active = False
                    self.peer_reply_deadline = now + PEER_REPLY
                    self.set_phase(now, "WAIT_FREQ_PAIR")
        elif self.phase == "WAIT_FREQ_PAIR":
            if self.link_ready:
                self.event = "LINKED"
                self.set_phase(now, "LINKED")
            elif now >= self.peer_reply_deadline:
                if self.resend < ASK_RESEND_MAX:
                    self.resend += 1
                    self.ask_send_deadline = now
                    self.ask_sent = False
                    self.tx_active = False
                    self.link_ready = False
                    self.set_phase(now, "SEND_ASK_FREQ_PAIR")
                else:
                    self.event = "GIVEUP"
                    self.set_phase(now, "GIVEUP")
        return (self.phase != p0) or did_send

    def step(self, now):
        for _ in range(20):
            if not self._advance(now):
                break


def run(air, nodes, t_end):
    """Advance both nodes ms-by-ms, delivering air events before each step."""
    t = 0
    while t <= t_end:
        for (tm, dst, kind) in air.due(t):
            if dst is not None:
                dst.receive(kind, tm)
        for n in nodes:
            n.step(t)
        t += 1


class TestHandshake(unittest.TestCase):
    """Four scenarios covering the happy path and every timeout/give-up exit."""

    def test_happy_path(self):
        air = Air()
        listen = ListenNode(air)
        scan = ScanNode(air)
        listen.scan = scan
        scan.listen = listen
        listen.on_detect(0)
        scan.enter(0)
        run(air, [listen, scan], 10000)

        self.assertEqual(listen.log, [
            (850, 'LISTEN', 'QUIET_OBSERVE'),
            (1250, 'LISTEN', 'SELF_REPLY'),
            (2250, 'LISTEN', 'WAIT_ASK_FREQ_PAIR'),
            (6030, 'LISTEN', 'SEND_FREQ_PAIR'),
            (9570, 'LISTEN', 'LINKED'),
        ])
        self.assertEqual(scan.log, [
            (0, 'SCAN', 'SWEEP'),
            (850, 'SCAN', 'WAIT_REPLY'),
            (1490, 'SCAN', 'SEND_ASK_FREQ_PAIR'),
            (6030, 'SCAN', 'WAIT_FREQ_PAIR'),
            (9570, 'SCAN', 'LINKED'),
        ])
        self.assertEqual(listen.event, "LINKED")
        self.assertEqual(scan.event, "LINKED")

    def test_scan_wait_reply_timeout_giveup(self):
        air = Air()
        scan = ScanNode(air)
        scan.enter(0)
        run(air, [scan], 14000)

        self.assertEqual(scan.log, [
            (0, 'SCAN', 'SWEEP'),
            (850, 'SCAN', 'WAIT_REPLY'),
            (13850, 'SCAN', 'GIVEUP'),
        ])
        self.assertEqual(scan.event, "GIVEUP")

    def test_listen_resend_then_reset(self):
        air = Air()
        listen = ListenNode(air)
        listen.on_detect(0)
        run(air, [listen], 19500)

        self.assertEqual(listen.log, [
            (850, 'LISTEN', 'QUIET_OBSERVE'),
            (1250, 'LISTEN', 'SELF_REPLY'),
            (2250, 'LISTEN', 'WAIT_ASK_FREQ_PAIR'),
            (10250, 'LISTEN', 'SELF_REPLY'),
            (11250, 'LISTEN', 'WAIT_ASK_FREQ_PAIR'),
            (19250, 'LISTEN', 'SWEEP'),
        ])
        self.assertEqual(listen.event, "RESET_TO_SWEEP")

    def test_scan_resend_then_giveup(self):
        air = Air()
        scan = ScanNode(air)
        scan.enter(0)
        air.post(1490, scan, "1010")   # scan confirms the 1010 waveform at 1490ms
        run(air, [scan], 38000)

        self.assertEqual(scan.log, [
            (0, 'SCAN', 'SWEEP'),
            (850, 'SCAN', 'WAIT_REPLY'),
            (1490, 'SCAN', 'SEND_ASK_FREQ_PAIR'),
            (6030, 'SCAN', 'WAIT_FREQ_PAIR'),
            (14030, 'SCAN', 'SEND_ASK_FREQ_PAIR'),
            (17570, 'SCAN', 'WAIT_FREQ_PAIR'),
            (25570, 'SCAN', 'SEND_ASK_FREQ_PAIR'),
            (29110, 'SCAN', 'WAIT_FREQ_PAIR'),
            (37110, 'SCAN', 'GIVEUP'),
        ])
        self.assertEqual(scan.event, "GIVEUP")

    def test_worst_case_escape_is_covered_by_tx_done(self):
        # The 6000ms TX-done fallback must exceed the worst-case escaped
        # handshake frame (5460ms), otherwise a modulator that never reaches
        # IDLE would stall the handshake forever.
        self.assertLess(AIR_WORST_ESC, SEND_FP_TX_DONE)
        self.assertLess(AIR_WORST_ESC, ASK_TX_DONE)


if __name__ == "__main__":
    unittest.main(verbosity=2)