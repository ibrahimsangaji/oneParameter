import sys
import time
import serial
import struct
import db_connect
from collections import deque

# ---------- DB Helpers ----------
db = db_connect.connecting()
if not db:
    print("Error connecting to database")
    sys.exit(1)

def update_sensor_value(sensor_reader_id, pin, sensor_value):
    try:
        cursor = db.cursor()
        cursor.execute(
            "SELECT 1 FROM sensor_values WHERE sensor_reader_id = %s AND pin = %s",
            (sensor_reader_id, pin),
        )
        isExist = cursor.fetchone()
        if isExist:
            cursor.execute(
                "UPDATE sensor_values SET value = %s WHERE sensor_reader_id = %s AND pin = %s",
                (sensor_value, sensor_reader_id, pin),
            )
        else:
            cursor.execute(
                "INSERT INTO sensor_values(sensor_reader_id, pin, value) VALUES(%s, %s, %s)",
                (sensor_reader_id, pin, sensor_value),
            )
        db.commit()
        cursor.close()
    except Exception as e:
        print("Error updating sensor value (pm_alphasense_reader.py): ", e)

# ---------- OPC Reader as a Class ----------
class OPCReader:
    def __init__(self, port, baud, wait=1e-3, delay=2.0, read_interval=2.0):
        self.port = port
        self.baud = int(baud)
        self.wait = wait
        self.delay = delay
        self.read_interval = read_interval
        self.ser = None

        # state per instance (tidak tercampur)
        self.lastFlowRate = 0
        self.pm25_values = deque(maxlen=5)
        self.pm10_values = deque(maxlen=5)

    # ---- Serial ----
    def open_serial(self):
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                timeout=1.0,             # timeout realistis
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS,
                xonxoff=False,
                inter_byte_timeout=0.1,
                write_timeout=1.0,
            )
            print(f"[OK] Serial opened at {self.port} @ {self.baud}")
            try:
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
            except Exception as e:
                print("[!] Cannot reset buffers:", e)
            return True
        except Exception as e:
            print(f"[X] Error opening serial port {self.port} @ {self.baud}: {e}")
            self.ser = None
            return False

    def reopen_if_needed(self):
        if (self.ser is None) or (not self.ser.is_open):
            print("[WARN] Serial closed. Re-opening…")
            if not self.open_serial():
                time.sleep(2)
                return False
            self.initOPC()
            self.fanOn()
            self.LazOn()
            if self.delay > 0:
                time.sleep(self.delay)
        return True

    # ---- Low level helpers ----
    @staticmethod
    def isAckOk(nl: bytes) -> bool:
        # penting: tuple, bukan (a or b)
        return nl in (b"\xff\xf3", b"\xf3\xff")

    @staticmethod
    def combine_bytes(LSB, MSB):
        return (MSB << 8) | LSB

    @staticmethod
    def RHcon(ans):
        return 100.0 * (ans / (2**16 - 1))

    @staticmethod
    def Tempcon(ans):
        return -45.0 + 175.0 * (ans / (2**16 - 1))

    def read_all(self, chunk_size=86):
        """Baca dalam potongan tetap; selesai saat chunk tidak penuh (mengandalkan timeout)."""
        if not self.ser or not self.ser.timeout:
            raise TypeError('Port needs to have a timeout set!')
        read_buffer = b""
        while True:
            byte_chunk = self.ser.read(size=chunk_size)
            read_buffer += byte_chunk
            if len(byte_chunk) != chunk_size:
                break
        return read_buffer

    @staticmethod
    def rightbytes(response):
        """Ambil byte ke-2,4,6,... bila setiap byte data diprefiks 0xFF (cek protokolmu)."""
        hist_response = []
        for j, k in enumerate(response):
            if ((j + 1) % 2) == 0:
                hist_response.append(k)
        return hist_response

    # ---- Device control ----
    def initOPC(self):
        time.sleep(1)
        self.ser.write(bytearray([0x5A, 0x01])); nl = self.ser.read(3); print(nl); time.sleep(self.wait)
        self.ser.write(bytearray([0x5A, 0x03])); nl = self.ser.read(9); print(nl); time.sleep(self.wait)
        self.ser.write(bytearray([0x5A, 0x02, 0x92, 0x07])); nl = self.ser.read(2); print(nl); time.sleep(self.wait)

    def fanOff(self):
        print("[FAN] Turning OFF")
        T = 0
        while True:
            self.ser.write(b"\x61\x03"); nl = self.ser.read(2); T += 1
            if self.isAckOk(nl):
                time.sleep(self.wait)
                self.ser.write(b"\x61\x02"); nl = self.ser.read(2); time.sleep(2)
                print("[FAN] OFF")
                return "OFF"
            elif T > 20:
                print("[FAN] Reset SPI and retry")
                time.sleep(3); self.initOPC(); T = 0
            else:
                time.sleep(self.wait * 10)

    def fanOn(self):
        print("[FAN] Turning ON")
        T = 0
        while True:
            self.ser.write(b"\x61\x03"); nl = self.ser.read(2); T += 1
            if self.isAckOk(nl):
                time.sleep(self.wait)
                self.ser.write(b"\x61\x03"); nl = self.ser.read(2); time.sleep(2)
                print("[FAN] ON")
                return "ON"
            elif T > 20:
                print("[FAN] Reset SPI and retry")
                time.sleep(3); self.initOPC(); T = 0
            else:
                time.sleep(self.wait * 10)

    def LazOn(self):
        print("[LASER] Turning ON")
        T = 0
        while True:
            self.ser.write(b"\x61\x03"); nl = self.ser.read(2); T += 1
            if self.isAckOk(nl):
                time.sleep(self.wait)
                self.ser.write(b"\x61\x07"); nl = self.ser.read(2); time.sleep(self.wait)
                print("[LASER] ON")
                return "ON"
            elif T > 20:
                print("[LASER] Reset SPI and retry")
                time.sleep(3); self.initOPC(); T = 0
            else:
                time.sleep(self.wait * 10)

    def LazOff(self):
        print("[LASER] Turning OFF")
        T = 0
        while True:
            self.ser.write(b"\x61\x03"); nl = self.ser.read(2); T += 1
            if self.isAckOk(nl):
                time.sleep(self.wait)
                self.ser.write(b"\x61\x06"); nl = self.ser.read(2); time.sleep(self.wait)
                print("[LASER] OFF")
                return "OFF"
            elif T > 20:
                print("[LASER] Reset SPI and retry")
                time.sleep(3); self.initOPC(); T = 0
            else:
                time.sleep(self.wait * 10)

    # ---- Parsing frames ----
    def Histdata(self, ans):
        data = {}
        for i in range(24):
            data[f"Bin {i}"] = self.combine_bytes(ans[2*i], ans[2*i+1])
        data['MToF']    = struct.unpack('f', bytes(ans[48:52]))[0]
        data['period']  = self.combine_bytes(ans[52], ans[53])
        data['FlowRate']= self.combine_bytes(ans[54], ans[55])
        data['OPC-T']   = self.Tempcon(self.combine_bytes(ans[56], ans[57]))
        data['OPC-RH']  = self.RHcon(self.combine_bytes(ans[58], ans[59]))
        data['pm1']     = struct.unpack('f', bytes(ans[60:64]))[0]
        data['pm2.5']   = struct.unpack('f', bytes(ans[64:68]))[0]
        data['pm10']    = struct.unpack('f', bytes(ans[68:72]))[0]
        data['Check']   = self.combine_bytes(ans[84], ans[85])
        return data

    def getData(self):
        print("[READ] Get PM data")
        T = 0
        while True:
            self.ser.write(b"\x61\x32")
            nl = self.ser.read(2)
            T += 1
            # print("ACK:", nl)
            if self.isAckOk(nl):
                for _ in range(14):
                    self.ser.write(b"\x61\x01")
                    time.sleep(0.00001)
                ans = bytearray(self.read_all())
                ans = self.rightbytes(ans)
                if len(ans) < 14:  # sanity
                    print("[READ] Short frame for data, retry…")
                    return None
                b1, b2, b3 = ans[0:4], ans[4:8], ans[8:12]
                c1 = struct.unpack('f', bytes(b1))[0]
                c2 = struct.unpack('f', bytes(b2))[0]
                c3 = struct.unpack('f', bytes(b3))[0]
                # check = self.combine_bytes(ans[12], ans[13])  # if needed
                return [c1, c2, c3]
            elif T > 20:
                print("[READ] Reset SPI")
                time.sleep(3)
                self.initOPC()
                return None
            else:
                time.sleep(self.wait * 10)

    def getHist(self):
        T = 0
        while True:
            self.ser.write(b"\x61\x30")
            nl = self.ser.read(2)
            T += 1
            if self.isAckOk(nl):
                for _ in range(86):
                    self.ser.write(b"\x61\x01")
                    time.sleep(0.000001)
                time.sleep(self.wait)
                ans = bytearray(self.read_all())
                ans = self.rightbytes(ans)
                if len(ans) < 86:   # sanity
                    print("[HIST] Short frame, retry…")
                    return "ERROR"
                return self.Histdata(ans)
            if T > 20:
                time.sleep(self.wait)
                self.initOPC()
                print("[HIST] ERROR")
                return "ERROR"
            else:
                time.sleep(self.wait * 10)

    # ---- Filtering & One-shot read ----
    @staticmethod
    def updateMovingAverage(new_value, value_deque: deque):
        value_deque.append(float(new_value))
        return sum(value_deque) / len(value_deque)

    def readOnce(self):
        pm = self.getData()
        if pm is None:
            return None
        c1, c2, c3 = pm  # pm1, pm2.5, pm10 sesuai protokol

        pm25_filt = self.updateMovingAverage(c2, self.pm25_values)
        pm10_filt = self.updateMovingAverage(c3, self.pm10_values)

        hist = self.getHist()
        if isinstance(hist, dict) and "FlowRate" in hist:
            self.lastFlowRate = hist["FlowRate"]

        data = [0] * 8
        data[0] = 0               # status placeholder
        data[1] = c2              # PM2.5_RAW
        data[2] = pm25_filt       # PM2.5_FILT
        data[3] = pm25_filt       # PM2.5_FINE (pakai sama; pisahkan jika butuh algoritma lain)
        data[4] = c3              # PM10_RAW
        data[5] = pm10_filt       # PM10_FILT
        data[6] = pm10_filt       # PM10_FINE
        data[7] = self.lastFlowRate  # periksa skala (mau /100 atau tidak)
        return data

# ---------- Main Loop ----------
def main():
    if len(sys.argv) < 2:
        print(f"Usage: python3 {sys.argv[0]} <sensor_reader_id>")
        sys.exit(2)

    sensor_reader_id = str(sys.argv[1])

    cursor = db.cursor(dictionary=True)
    cursor.execute(
        "SELECT sensor_code, baud_rate FROM sensor_readers WHERE id = %s",
        (sensor_reader_id,),
    )
    result = cursor.fetchone()
    cursor.close()

    if not result:
        print(f"Sensor Reader with id {sensor_reader_id} not found")
        return

    port = result["sensor_code"]
    baud = result["baud_rate"]

    reader = OPCReader(port, baud)

    try:
        if not reader.open_serial():
            print("[X] Cannot open serial port")
            return

        time.sleep(2)
        reader.initOPC()
        if not reader.fanOn():
            print("[X] Failed to turn FAN ON"); return
        if not reader.LazOn():
            print("[X] Failed to turn LASER ON"); return

        if reader.delay > 0:
            time.sleep(reader.delay)

        print("[READY] OPC running. Reading PM in loop… (Ctrl+C to exit)")

        while True:
            if not reader.reopen_if_needed():
                continue

            values = reader.readOnce()
            if values is None:
                print("[WARN] Read failed, trying light re-init…")
                reader.initOPC()
                time.sleep(1)
                continue

            if float(values[1]) == 0.0 and float(values[4]) == 0.0:
                print("[FILTER] Drop all-zero frame (loop level)")
                time.sleep(0.5)
                continue

            now = time.strftime("%Y-%m-%d %H:%M:%S")
            try:
                data = values
                sensor_values = [None] * 8
                sensor_values[0] = f"PM2.5_DATA_STAT;{int(data[0])};{now}"
                sensor_values[1] = f"PM2.5_RAW;{round(float(data[1]), 2)};{now}"
                sensor_values[2] = f"PM2.5_FILT;{round(float(data[2]), 2)};{now}"
                sensor_values[3] = f"PM2.5_FINE;{round(float(data[3]), 2)};{now}"
                sensor_values[4] = f"PM10_RAW;{round(float(data[4]), 2)};{now}"
                sensor_values[5] = f"PM10_FILT;{round(float(data[5]), 2)};{now}"
                sensor_values[6] = f"PM10_FINE;{round(float(data[6]), 2)};{now}"
                # Jika protokol mengirim FlowRate dalam centi-unit, aktifkan pembagian /100.0
                sensor_values[7] = f"FLOW_RATE;{round(float(data[7]) / 100.0, 2)};{now}"
            except Exception as e:
                print("Error composing sensor values:", e)
                time.sleep(1)
                continue

            for pin in range(0, 8):
                update_sensor_value(sensor_reader_id, pin, sensor_values[pin])

            time.sleep(reader.read_interval)

    except KeyboardInterrupt:
        print("\n[EXIT] KeyboardInterrupt received, turning OFF laser & fan…")
    except Exception as e:
        print("[FATAL] ", e)
    finally:
        try:
            if reader.ser and reader.ser.is_open:
                reader.LazOff()
                reader.fanOff()
        except Exception as e:
            print("[!] Failed to turn OFF laser/fan:", e)
        try:
            if reader.ser and reader.ser.is_open:
                reader.ser.close()
        except:
            pass

if __name__ == "__main__":
    main()
