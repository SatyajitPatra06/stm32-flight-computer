"""A pretend flight computer on a virtual CAN bus.

It exists only to check the test scripts without hardware. It is NOT the
firmware: passing tests against it says nothing about the real board.
"""
import random
import threading
import time

import can


class SimBoard:
    def __init__(self, db, channel):
        self.db, self.bus = db, can.Bus(interface="virtual", channel=channel)
        self.boot_count, self.bad = 0, 0
        self.reset("POWER_ON", None)
        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def reset(self, cause, fault):
        self.boot_count += 1
        self.bad = self.bad + 1 if fault else self.bad
        self.cause, self.fault = cause, fault
        self.safe = self.bad >= 3
        self.t0 = time.monotonic()
        self.sent, self.boots, self.counter = {}, 0, 0
        self.servo, self.servo_t = [1500] * 4, None
        self.logging, self.log_hung, self.samples, self.silent_until = not self.safe, False, 0, 0

    def send(self, name, **sig):
        m = self.db.get_message_by_name(name)
        self.bus.send(can.Message(arbitration_id=m.frame_id, data=m.encode(sig), is_extended_id=False))

    def due(self, name, period):
        now = time.monotonic()
        t = self.sent.setdefault(name, now)
        if now < t:
            return False
        self.sent[name] = t + period
        return True

    def command(self, m):
        cmd, arg = int(m["cmd"]), m["arg"]
        status = 0
        if cmd not in range(1, 8):
            status = 1
        elif (cmd == 4 and arg != 0xB007B007) or (cmd == 6 and not 1 <= arg <= 6):
            status = 2
        elif cmd in (2, 3, 7) and self.safe:
            status = 4
        self.send("FC_CMD_ACK", cmd=cmd, seq=m["seq"], status=status, detail=0)
        if status:
            return
        if cmd in (2, 3):
            self.logging = cmd == 2
        elif cmd == 4:
            self.reset("SOFTWARE", None)
        elif cmd == 5:
            self.bad, self.fault = 0, None
        elif cmd == 6 and arg == 6:
            self.log_hung = True
        elif cmd == 6:
            time.sleep(0.7 if arg == 1 else 0.05)
            fault = {1: (8, 1, 0, 0), 2: (3, 0, 0x8200, 0), 3: (5, 0, 0, 0), 4: (7, 0, 0, 99), 5: (4, 0, 0x02000000, 0)}[arg]
            self.reset("IWDG" if arg == 1 else "SOFTWARE", fault)

    def loop(self):
        while self.running:
            msg = self.bus.recv(0.001)
            if msg and msg.arbitration_id in (16, 32):
                m = self.db.decode_message(msg.arbitration_id, msg.data, decode_choices=False)
                if msg.arbitration_id == 16:
                    self.command(m)
                elif not self.safe:
                    self.servo = [min(2000, max(1000, m[f"s{i}"])) for i in range(1, 5)]
                    self.servo_t = time.monotonic()
            up = int((time.monotonic() - self.t0) * 1000)
            mode = 3 if self.safe else 0 if up < 50 else 2 if self.log_hung and up > 0 else 1
            if self.boots < 3 and self.due("boot", 0.1):
                self.boots += 1
                self.send("FC_BOOT", reset_cause=self.cause, mode=3 if self.safe else 1, boot_count=self.boot_count,
                          fault_valid=int(bool(self.fault)), fw_major=0, fw_minor=1, fw_patch=0)
                if self.fault:
                    kind, task, cfsr, aux = self.fault
                    self.send("FC_FAULT_A", pc=0x08001234, lr=0x08001001)
                    self.send("FC_FAULT_B", cfsr=cfsr, fault_type=kind, task_index=task, aux=aux)
            if self.due("hb", 0.1):
                self.send("FC_HEARTBEAT", uptime_ms=up, mode=mode,
                          task_ok_mask=1 if self.safe else 0x0F if self.log_hung else 0x1F,
                          counter=self.counter & 255, cpu_load=12.5)
                self.counter += 1
                failsafe = self.servo_t is None or time.monotonic() - self.servo_t > 0.5
                s = [1500] * 4 if failsafe else self.servo
                self.send("FC_SERVO_STATUS", s1=s[0], s2=s[1], s3=s[2], s4=s[3], failsafe=int(failsafe))
                self.send("FC_TASK_STATS", task_index=self.counter % 5, stack_free=200, checkin_age=5, flags=1)
            if self.due("log", 1.0):
                self.send("FC_LOG_STATUS", state=1 if self.logging else 0, file_idx=1, dropped=0, kib_written=up // 40)
            if self.safe:
                continue
            if self.due("imu", 0.01):
                n = lambda s: random.gauss(0, s)
                self.samples += 10
                self.send("FC_IMU_ACCEL", ax=n(.002), ay=n(.002), az=1 + n(.002), temp=30)
                self.send("FC_IMU_GYRO", gx=n(.05), gy=n(.05), gz=n(.05), sample_ctr=self.samples & 0xFFFF)
            if self.due("baro", 0.04):
                self.send("FC_BARO", pressure=100800 + random.gauss(0, 2), temp=28, status=0)
                self.send("FC_ALT", alt=random.gauss(0, .1), vspeed=0, ref_set=1)
            if self.due("gps", 0.2):
                self.send("FC_GPS_STATUS", fix_type=0, num_sv=0, hdop=0, alt_msl=0)

    def stop(self):
        self.running = False
        self.thread.join()
        self.bus.shutdown()
