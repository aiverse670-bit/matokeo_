from machine import Pin, PWM, SoftSPI
import time
import network
import urequests
import json




WIFI_SSID = "Test 202344"
WIFI_PASS = "55555555"

BIN_URL = "https://api.jsonbin.io/v3/b/6af90debffd5d16053c22acd"
API_KEY = "$2a$10$maLvoyo0VgmLHLKdgK1dvOZkvZ3aVdZReXJSBdf7NidE08ajvPeVK"

PRODUCT_LIST = [
    "DC Motor",
    "ESP32 Microcontroller",
    "L298N Motor Driver",
    "Ultrasonic Sensor HC-SR04",
    "LM2596 Buck Converter"
]

HX = 5                
SCAN_INTERVAL_MS = 100  


# 2. cod e to controll the ir sensors and motor

ENA = PWM(Pin(25), freq=1000)
IN1 = Pin(26, Pin.OUT)
IN2 = Pin(27, Pin.OUT)

ENB = PWM(Pin(33), freq=1000)
IN3 = Pin(14, Pin.OUT)
IN4 = Pin(12, Pin.OUT)

left_sensor = Pin(32, Pin.IN)
right_sensor = Pin(35, Pin.IN)

FORWARD_SPEED = 270
TURN_SPEED = 600


def forward():
    ENA.duty(FORWARD_SPEED)
    ENB.duty(FORWARD_SPEED)
    IN1.value(1)
    IN2.value(0)
    IN3.value(0)
    IN4.value(1)


def turn_left():
    ENA.duty(0)
    ENB.duty(TURN_SPEED)
    IN1.value(0)
    IN2.value(0)
    IN3.value(0)
    IN4.value(1)


def turn_right():
    ENA.duty(TURN_SPEED)
    ENB.duty(0)
    IN1.value(1)
    IN2.value(0)
    IN3.value(0)
    IN4.value(0)


def stop():
    ENA.duty(0)
    ENB.duty(0)



# 3. github code for the rfid 

class MFRC522:
    OK = 0
    NOTAGERR = 1
    ERR = 2

    REQIDL = 0x26
    REQALL = 0x52
    PICC_ANTICOLL1 = 0x93

    def __init__(self, sck, mosi, miso, rst, cs):
        self.sck = Pin(sck, Pin.OUT)
        self.mosi = Pin(mosi, Pin.OUT)
        self.miso = Pin(miso)
        self.rst = Pin(rst, Pin.OUT)
        self.cs = Pin(cs, Pin.OUT)

        self.rst.value(0)
        self.cs.value(1)
        time.sleep_ms(50)

        self.spi = SoftSPI(baudrate=100000, polarity=0, phase=0, sck=self.sck, mosi=self.mosi, miso=self.miso)

        self.rst.value(1)
        time.sleep_ms(50)
        self.init()

    def _wreg(self, reg, val):
        self.cs.value(0)
        self.spi.write(bytes([((reg << 1) & 0x7E), val & 0xFF]))
        self.cs.value(1)

    def _rreg(self, reg):
        self.cs.value(0)
        self.spi.write(bytes([(((reg << 1) & 0x7E) | 0x80)]))
        val = self.spi.read(1)
        self.cs.value(1)
        return val[0]

    def _sflags(self, reg, mask):
        self._wreg(reg, self._rreg(reg) | mask)

    def _cflags(self, reg, mask):
        self._wreg(reg, self._rreg(reg) & (~mask))

    def _tocard(self, cmd, send):
        recv = []
        bits = irq_en = wait_irq = n = 0
        stat = self.ERR

        if cmd == 0x0E:
            irq_en = 0x12
            wait_irq = 0x10
        elif cmd == 0x0C:
            irq_en = 0x77
            wait_irq = 0x30

        self._wreg(0x02, irq_en | 0x80)
        self._cflags(0x04, 0x80)
        self._sflags(0x0A, 0x80)
        self._wreg(0x01, 0x00)

        for c in send:
            self._wreg(0x09, c)
        self._wreg(0x01, cmd)

        if cmd == 0x0C:
            self._sflags(0x0D, 0x80)

        i = 2000
        while True:
            n = self._rreg(0x04)
            i -= 1
            if not ((i != 0) and not (n & 0x01) and not (n & wait_irq)):
                break

        self._cflags(0x0D, 0x80)

        if i:
            if (self._rreg(0x06) & 0x1B) == 0x00:
                stat = self.OK
                if n & irq_en & 0x01:
                    stat = self.NOTAGERR
                elif cmd == 0x0C:
                    n = self._rreg(0x0A)
                    lbits = self._rreg(0x0C) & 0x07
                    bits = (n - 1) * 8 + lbits if lbits != 0 else n * 8
                    n = max(1, min(n, 16))
                    for _ in range(n):
                        recv.append(self._rreg(0x09))
            else:
                stat = self.ERR

        return stat, recv, bits

    def init(self):
        self.reset()
        time.sleep_ms(50)
        self._wreg(0x2A, 0x8D)
        self._wreg(0x2B, 0x3E)
        self._wreg(0x2D, 30)
        self._wreg(0x2C, 0)
        self._wreg(0x15, 0x40)
        self._wreg(0x11, 0x3D)
        self._wreg(0x26, 0x70)
        self.antenna_on()

    def reset(self):
        self._wreg(0x01, 0x0F)

    def antenna_on(self):
        if ~(self._rreg(0x14) & 0x03):
            self._sflags(0x14, 0x03)

    def request(self, mode):
        self._wreg(0x0D, 0x07)
        (stat, recv, bits) = self._tocard(0x0C, [mode])
        if (stat != self.OK) or (bits != 0x10):
            stat = self.ERR
        return stat, bits

    def anticoll(self):
        ser_chk = 0
        self._wreg(0x0D, 0x00)
        (stat, recv, bits) = self._tocard(0x0C, [self.PICC_ANTICOLL1, 0x20])
        if stat == self.OK:
            if len(recv) == 5:
                for i in range(4):
                    ser_chk ^= recv[i]
                if ser_chk != recv[4]:
                    stat = self.ERR
            else:
                stat = self.ERR
        return stat, recv



# 4. code to connect to my wifi and cloud in jsonbin

def connect_wifi():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        print("Connecting to Wi-Fi '{}'...".format(WIFI_SSID))
        wlan.connect(WIFI_SSID, WIFI_PASS)
        timeout = 10
        while not wlan.isconnected() and timeout > 0:
            time.sleep(1)
            timeout -= 1
            print(".", end="")
        print("")

    if wlan.isconnected():
        print("Wi-Fi Connected! IP:", wlan.ifconfig()[0])
        return True
    else:
        print("Wi-Fi Connection Failed!")
        return False


def push_batch_to_cloud(batch_logs):
    if not connect_wifi():
        print("Skipping cloud sync due to no Wi-Fi connection.")
        return

    headers = {
        "Content-Type": "application/json",
        "X-Master-Key": API_KEY
    }

    try:
        print("Fetching existing logs from cloud...")
        res = urequests.get(BIN_URL, headers=headers)
        response_data = res.json()
        res.close()

        existing_logs = response_data.get("record", {}).get("logs", [])
        if not isinstance(existing_logs, list):
            existing_logs = []

        for entry in batch_logs:
            existing_logs.append(entry)

        print("Uploading updated logs batch to cloud...")
        payload = {"logs": existing_logs}
        put_res = urequests.put(BIN_URL, headers=headers, data=json.dumps(payload))
        put_res.close()
        print("-> Cloud successfully updated with batch logs!")

    except Exception as e:
        print("Cloud sync error:", e)





rdr = MFRC522(sck=18, mosi=23, miso=19, rst=4, cs=5)

batch_logs = []
scanned_history = set()

current_state = "STOPPED"   # tracks movement so we only print on change
last_scan_ms = time.ticks_ms()

print("Chip Version:", hex(rdr._rreg(0x37)))
print("ROBOT STARTED: line following + RFID scanning")
print("Collecting {} new tags per cloud batch...\n".format(HX))

while True:
    left = left_sensor.value()
    right = right_sensor.value()

    # BLACK = 1, WHITE = 0
    if left == 0 and right == 0:
        new_state = "MOVING FORWARD"
        forward()
    elif left == 1 and right == 0:
        new_state = "TURNING LEFT"
        turn_left()
    elif left == 0 and right == 1:
        new_state = "TURNING RIGHT"
        turn_right()
    else:
        new_state = "STOPPED"
        stop()

    if new_state != current_state:
        current_state = new_state
        print("[MOVE] {}".format(current_state))

    # place for rfid scanning
    now = time.ticks_ms()
    if time.ticks_diff(now, last_scan_ms) >= SCAN_INTERVAL_MS:
        last_scan_ms = now

        (stat, tag_type) = rdr.request(rdr.REQALL)
        if stat == rdr.OK:
            (stat, raw_uid) = rdr.anticoll()
            if stat == rdr.OK:
                tag_id = "{:02X}{:02X}{:02X}{:02X}".format(
                    raw_uid[0], raw_uid[1], raw_uid[2], raw_uid[3])

                if tag_id in scanned_history:
                    print("[SCAN] Tag {} already recorded (while {})".format(tag_id, current_state))
                else:
                    scanned_history.add(tag_id)

                    product_name = PRODUCT_LIST[len(batch_logs)]
                    batch_logs.append({
                        "tag": tag_id,
                        "product": product_name,
                        "timestamp": time.time()
                    })

                    print("[SCAN] ({}/{}) Tag: {} | Product: {} | while {}".format(
                        len(batch_logs), HX, tag_id, product_name, current_state))

                    if len(batch_logs) >= HX:
                        # STOP the robot first: cloud sync blocks for seconds
                        stop()
                        current_state = "STOPPED"
                        print("[MOVE] STOPPED (syncing to cloud)")

                        print("\n--- BATCH REACHED HX LIMIT ---")
                        print(json.dumps({"logs": batch_logs}))
                        push_batch_to_cloud(batch_logs)
                        print("------------------------------\n")

                        batch_logs = []
                        print("Batch reset. Resuming...\n")

    time.sleep_ms(10)