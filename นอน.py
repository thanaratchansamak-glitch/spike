from spike import Motor, ColorSensor, DistanceSensor
from spike.control import wait_for_seconds
from time import sleep_ms
from hub import port
import struct, time

# Ports
steer = Motor("B")
drive = Motor("D")
floor = ColorSensor("A")
dist = DistanceSensor("C")

# Steering: calibrated values from team (ปรับแก้เอียงซ้าย 3 องศา: CENTER เดิม 357 -> 0)
CENTER = 0
LEFT = 340
RIGHT = 31 # *** ปรับองศาเลี้ยวขวาเป็น 43 ตามต้องการ ***
STEER_SPEED = 85

# Drive (ความเร็วมอเตอร์ พอร์ต D)
FAST = 20
SLOW = 12
TURN_SPEED = 18
AVOID = 14

# Sensors
OBSTACLE_CM = 38.0
SLOW_CM = 55.0
GREEN_ID = 1
RED_ID = 2

# Field Settings (ทวนเข็มนาฬิกา: เลี้ยวที่เส้นสีน้ำเงิน / นับรอบที่เส้นสีส้ม)
ORANGE_PER_LAP = 4
TARGET_LAPS = 3
TURN_DIRECTION = ["RIGHT", "RIGHT", "RIGHT", "RIGHT"]

BLUE_LOCK = 900
ORANGE_LOCK = 1000

# Safety test
SAFE_TEST = True
TEST_TIMEOUT_S = 180

# Avoidance starting values
AVOID_TURN_S = [0.80, 0.80, 0.70, 0.80]  # *** ปรับระยะเวลาเลี้ยวแยกต่อโค้ง (โค้ง1, โค้ง2, โค้ง3, โค้ง4) ***
AVOID_FORWARD_S = 1.25


class Block:

    __slots__ = ("x", "y", "width", "height", "ID")

    def __init__(self, x, y, w, h, ID):
        self.x = x
        self.y = y
        self.width = w
        self.height = h
        self.ID = ID


class HuskyLens:

    H1 = b"\x55\xaa\x11"
    V2H = b"\x55\xaa"
    V1_REQ = 0x20
    V1_ALG = 0x2D
    V1_KNOCK = 0x2C
    V1_INFO = 0x29
    V1_BLOCK = 0x2A
    V1_OK = 0x2E
    V2_KNOCK = 0x00
    V2_RESULT = 0x01
    V2_ALG = 0x0A
    V2_OK = 0x1A
    V2_INFO = 0x1B
    V2_BLOCK = 0x1C

    def __init__(self, name="E", baud=9600):
        self.uart = getattr(port, name)
        self.uart.mode(1)
        sleep_ms(300)
        self.uart.baud(baud)
        self.uart.pwm(100)
        sleep_ms(2200)
        try:
            self.uart.read(64)
        except:
            pass
        self.version = None
        self._detect()

    def _sum(self, d):
        s = 0
        for b in d:
            s = (s + b) & 255
        return s

    def _avail(self):
        try:
            return self.uart.waiting()
        except:
            try:
                return self.uart.any()
            except:
                return True

    def _readn(self, n):
        o = bytearray()
        loops = 0
        while len(o) < n and loops < 700:
            if self._avail():
                b = self.uart.read(1)
                if b:
                    o.extend(b)
            else:
                sleep_ms(1)
            loops += 1
        return bytes(o)

    def _write(self, d):
        self.uart.write(d)
        sleep_ms(5)

    def _flush(self):
        for _ in range(5):
            if self._avail():
                try:
                    self.uart.read(64)
                except:
                    pass
            else:
                break

    def _cmd1(self, c, p=b""):
        n = len(p)
        m = bytearray(6 + n)
        m[0:3] = self.H1
        m[3] = n
        m[4] = c
        if n:
            m[5 : 5 + n] = p
        m[5 + n] = self._sum(m[: 5 + n])
        self._write(bytes(m))

    def _read1(self):
        for _ in range(80):
            if self._readn(3) == self.H1:
                break
        else:
            return None, None
        z = self._readn(2)
        if len(z) < 2:
            return None, None
        n = z[0]
        c = z[1]
        p = self._readn(n)
        q = self._readn(1)
        if len(q) != 1:
            return None, None
        chk = bytearray(self.H1)
        chk.append(n)
        chk.append(c)
        chk.extend(p)
        if q[0] == self._sum(chk):
            return c, p
        return None, None

    def _cmd2(self, c, a=0, p=b""):
        n = len(p)
        m = bytearray(6 + n)
        m[0] = 0x55
        m[1] = 0xAA
        m[2] = c
        m[3] = a
        m[4] = n
        if n:
            m[5 : 5 + n] = p
        m[5 + n] = self._sum(m[: 5 + n])
        self._write(bytes(m))

    def _read2(self):
        h = self._readn(5)
        if len(h) != 5 or h[0] != 0x55 or h[1] != 0xAA:
            return None
        p = self._readn(h[4] + 1)
        if len(p) != h[4] + 1:
            return None
        return h + p

    def knock(self):
        if self.version == 1:
            self._cmd1(self.V1_KNOCK)
            for _ in range(6):
                c, _ = self._read1()
                if c == self.V1_OK:
                    return True
                sleep_ms(10)
            return False
        self._cmd2(self.V2_KNOCK)
        for _ in range(4):
            p = self._read2()
            if p is not None and len(p) >= 3 and p[2] == self.V2_OK:
                return True
            sleep_ms(50)
        return False

    def _detect(self):
        self.version = 2
        if self.knock():
            print("HUSKY V2")
            return
        self.version = 1
        if self.knock():
            print("HUSKY V1")
            return
        self.version = None

    def mode_object_recognition(self):
        if self.version == 1:
            self._cmd1(self.V1_ALG, struct.pack("h", 4))
        elif self.version == 2:
            p = bytearray([4, 0])
            p.extend(struct.pack("<hhhh", 0, 0, 0, 0))
            self._cmd2(self.V2_ALG, 0, bytes(p))
        else:
            return False
        return self.knock()

    def get_blocks(self):
        r = []
        if self.version == 1:
            self._cmd1(self.V1_REQ)
            c, p = self._read1()
            if c != self.V1_INFO or len(p) < 2:
                return r
            n = struct.unpack("h", p[:2])[0]
            for _ in range(n):
                c, d = self._read1()
                if c == self.V1_BLOCK and len(d) >= 10:
                    x, y, w, h, i = struct.unpack("hhhhh", d[:10])
                    r.append(Block(x, y, w, h, i))
            return r

        if self.version == 2:
            self._cmd2(self.V2_RESULT, 2)
            sleep_ms(15)
            p = self._read2()
            if p is None or len(p) < 9 or p[2] != self.V2_INFO:
                return r
            n = struct.unpack("<h", bytes(p[7:9]))[0]
            for _ in range(n):
                sleep_ms(5)
                q = self._read2()
                if q is not None and len(q) >= 15 and q[2] == self.V2_BLOCK:
                    i = struct.unpack("b", bytes(q[5:6]))[0]
                    x, y, w, h = struct.unpack("<hhhh", bytes(q[7:15]))
                    r.append(Block(x, y, w, h, i))
            self._flush()
        return r


def center():
    steer.run_to_position(CENTER, "shortest path", STEER_SPEED)


def left():
    steer.run_to_position(LEFT, "shortest path", STEER_SPEED)


def right():
    steer.run_to_position(RIGHT, "shortest path", STEER_SPEED)


def stop_car():
    drive.stop()
    center()


def get_rgb():
    v = floor.get_rgb_intensity()
    if v is None or len(v) < 3:
        return None
    return v[0], v[1], v[2]


def is_blue(v):
    try:
        if floor.get_color() == "blue":
            return True
    except:
        pass

    if v is None:
        return False
    r, g, b = v

    return (b > r * 1.15) and (b > g * 1.08)


def is_orange(v):
    try:
        c = floor.get_color()
        if c in ["red", "orange"]:
            return True
    except:
        pass

    if v is None:
        return False
    r, g, b = v

    return (r > b * 1.2) and (r > g * 1.05)


def marker():
    v = get_rgb()
    if is_orange(v):
        return "ORANGE"
    if is_blue(v):
        return "BLUE"
    return None


def find_obstacle(h):
    for b in h.get_blocks():
        if b.ID == GREEN_ID:
            return "LEFT", b # ตามกติกา WRO: สีเขียว ผ่านทางด้านซ้าย
    for b in h.get_blocks():
        if b.ID == RED_ID:
            return "RIGHT", b # ตามกติกา WRO: สีแดง ผ่านทางด้านขวา
    return None, None


# *** เพิ่มฟังก์ชันติดตามตำแหน่งป้าย X=160 แบบเรียลไทม์ ***
# *** ฟังก์ชันเล็งป้ายแบบลดการสะบัด (Deadband Tracking) ***
def track_target(b):
    if b is None:
        center()
        return
    err = b.x - 160
    # ถ้าป้ายอยู่ตรงกลางหน้ากล้องช่วง X=145 ถึง 175 ให้ล้อตรงทันที (ไม่สะบัดไปมา)
    if abs(err) <= 15:
        center()
        return
    if err < 0:
        left() # ป้ายอยู่เบี่ยงซ้าย -> หักล้อซ้ายเล็งเข้าหา
    else:
        right() # ป้ายอยู่เบี่ยงขวา -> หักล้อขวาเล็งเข้าหา


def corner_turn(n):
    d = TURN_DIRECTION[(n - 1) % len(TURN_DIRECTION)]
    turn_s = AVOID_TURN_S[(n - 1) % len(AVOID_TURN_S)]  # เลือกเวลาเลี้ยวตามหมายเลขโค้ง (วนซ้ำทุก 4)
    print(">>> DETECTED BLUE <<< TURN:", n, d, "TIME:", turn_s)

    if d == "LEFT":
        left()
    else:
        right()

    drive.start(TURN_SPEED)
    wait_for_seconds(turn_s)

    center()
    drive.start(FAST)


def avoid(direction, b):
    print("AVOID ID", b.ID, "DIR", direction)
    drive.stop()

    # สเต็ป 1: เบี่ยงออกจากเสา
    if direction == "LEFT":
        left()
    elif direction == "RIGHT":
        right()
    else:
        center()
        return
    drive.start(AVOID)
    wait_for_seconds(AVOID_FORWARD_S) # เบี่ยงออก 1.25 วินาที

    # สเต็ป 2: ดึงพวงมาลัยกลับทิศตรงข้ามเพื่อตั้งลำรถให้ตรงขนานสนาม
    if direction == "LEFT":
        right()
    else:
        left()
    wait_for_seconds(0.5) # ตั้งลำกลับ 0.5 วินาที

    drive.stop()
    center()
    sleep_ms(100)
    drive.start(FAST)

print("WRO FE CAR V2.9 REALTIME-TRACKING-ENABLED")
center()

husky = HuskyLens("E", 9600)
if husky.version is None:
    stop_car()
    raise RuntimeError("HuskyLens connection failed")
if not husky.mode_object_recognition():
    stop_car()
    raise RuntimeError("HuskyLens object mode failed")
print("HUSKYLENS READY")

print("GO")
drive.start(FAST)

lap = 0
orange = 0
blue = 0
last_marker = None
last_marker_ms = 0
obstacle_lock = False
last_obstacle_ms = 0
start_ms = time.ticks_ms()

while True:
    now = time.ticks_ms()

    if SAFE_TEST and time.ticks_diff(now, start_ms) >= TEST_TIMEOUT_S * 1000:
        print("SAFE TEST TIMEOUT")
        stop_car()
        break

    if time.ticks_diff(now, start_ms) > 500:
        m = marker()
    else:
        m = None

    if m == "BLUE":
        if (
            last_marker != "BLUE"
            and time.ticks_diff(now, last_marker_ms) > BLUE_LOCK
        ):
            last_marker = "BLUE"
            last_marker_ms = now
            blue += 1
            corner_turn(blue)
            last_marker_ms = time.ticks_ms()
            continue
    elif m == "ORANGE":
        if (
            last_marker != "ORANGE"
            and time.ticks_diff(now, last_marker_ms) > ORANGE_LOCK
        ):
            last_marker = "ORANGE"
            last_marker_ms = now
            orange += 1
            print("ORANGE", orange, "/ 4")
            if orange >= ORANGE_PER_LAP:
                orange = 0
                lap += 1
                print("LAP", lap, "/ 3")
                if lap >= TARGET_LAPS:
                    print("3 LAPS COMPLETE -> PARKING AT START")
                    # วิ่งตรงเข้าจอดในช่องจุดเริ่มต้นเดิม
                    center()
                    drive.start(SLOW)
                    wait_for_seconds(0.8)
                    stop_car()
                    break
    elif m is None:
        # ยอมให้เคลียร์ last_marker เมื่อผ่านพ้นแถบสีมาแล้วอย่างน้อย 400ms เพื่อกันอ่านเบิ้ล
        if time.ticks_diff(now, last_marker_ms) > 400:
            last_marker = None

    d = dist.get_distance_cm()

    if d is not None:
        # เช็ค HuskyLens เฉพาะเมื่อมีวัตถุเข้ามาในระยะ เพื่อไม่ให้กล้องหน่วงการอ่านสี
        if d <= SLOW_CM:
            direction, b = find_obstacle(husky)
        else:
            direction, b = None, None

        # 1. ระยะเข้าใกล้: วิ่งความเร็ว SLOW + ปรับพวงมาลัยเล็งเข้าหาพิกัด X=160
        if lap < TARGET_LAPS and b is not None and OBSTACLE_CM < d <= SLOW_CM:
            drive.start(SLOW)
            track_target(b)
        elif d <= SLOW_CM:
            drive.start(SLOW)
        else:
            drive.start(FAST)

        # 2. ระยะประชิด: หักพวงมาลัยหลบออกข้างเฉพาะเมื่อเป็นป้ายสี WRO (เขียว-ซ้าย / แดง-ขวา)
        if lap < TARGET_LAPS and d <= OBSTACLE_CM:
            if (not obstacle_lock) or time.ticks_diff(now, last_obstacle_ms) > 1800:
                if b is None:
                    direction, b = find_obstacle(husky)

                if b is not None:
                    obstacle_lock = True
                    last_obstacle_ms = now
                    print("DIST", d, "cm | ID", b.ID, "X", b.x, "W", b.width, "AVOID DIR:", direction)
                    avoid(direction, b)
                else:
                    center()
        elif d > OBSTACLE_CM:
            obstacle_lock = False

    sleep_ms(15)
