"""Fake CyBot for testing the Conductor without the real robot"""
import math
import socket
import struct
import threading
import time
from comm_types import ObjectInfo, Pos
from comms import STATUS_SUCCESS, STATUS_FAILED

HOST = "127.0.0.1"
PORT = 2880         # 288 needs root on macOS

# How long a move, turn, or scan "takes", so the Conductor's busy flag can be tested
MOVE_DELAY = 0.5

# Conductor -> CyBot message sizes in bytes (including the ID)
MESSAGE_SIZES = {
    0x01:	3,		# Move Relative
    0x02:	3,		# Turn Relative
    0x03:	13,		# Move To
    0x04:	1,		# Return Home
    0x05:	1,		# Get Position
    0x06:	1,		# Map (Scan)
    0x08:	1,		# Get Objects
    0x09:	1,		# Get Distance in Front
    0x90:	2,		# Obstacle Encountered ack
    0x91:	2,		# Auto Move Update ack
    0x92:	2,		# Auto Scan Update ack
    0x93:	2,		# Border Detected ack
    0x94:	2		# String Message ack
}

# Border types sent with Border Detected
BORDER_BLACK = 0x01
BORDER_WHITE = 0x02

# String sent by String Message
FAKE_STRING = "Hello from the fake CyBot"

# Pretend objects, as if scanned from (0, 0, 0). Everything is in mm
FAKE_OBJECTS = [
    ObjectInfo(1, 60, 800, 780, 50, Pos(400, 693, 0), Pos(0, 0, 0)),
    ObjectInfo(2, 90, 1200, 1180, 110, Pos(0, 1200, 0), Pos(0, 0, 0)),
    ObjectInfo(3, 135, 600, 610, 170, Pos(-424, 424, 0), Pos(0, 0, 0))
]

# Distance reported by Get Distance in Front (mm)
FAKE_DISTANCE_AHEAD = 1000.0


class FakeCyBot:
    def __init__(self) -> None:
        self.pose = Pos(0, 0, 0)
        self.fail_next = False

        self.__conn: socket.socket | None = None
        self.__cur_msg: bytearray = bytearray()

        # Both the command thread and the keyboard thread send, so only let one send at a time
        self.__send_lock = threading.Lock()


    def serve(self) -> None:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((HOST, PORT))
        server.listen(1)

        # Keep accepting so the Conductor can be restarted without restarting this
        while True:
            print(f"Waiting for the Conductor on {HOST}:{PORT}...")
            self.__conn, addr = server.accept()
            print(f"Conductor connected from {addr[0]}:{addr[1]}")

            while True:
                try:
                    data = self.__conn.recv(1024)
                except (ConnectionResetError, OSError):
                    break

                # An empty read means the Conductor closed the connection
                if not data:
                    break

                self.__load(data)

            print("Conductor disconnected")
            self.__conn = None
            self.__cur_msg.clear()


    def __load(self, data:bytes) -> None:
        for byte in data:

            # Ignore stray bytes until we see the start of a known message
            if len(self.__cur_msg) == 0 and byte not in MESSAGE_SIZES:
                print(f"Ignoring unknown byte: {byte:02X}")
                continue

            self.__cur_msg.append(byte)

            # Once we have the whole message, handle it and start the next one
            if len(self.__cur_msg) == MESSAGE_SIZES[self.__cur_msg[0]]:
                self.__handle(bytes(self.__cur_msg))
                self.__cur_msg.clear()


    def __handle(self, msg:bytes) -> None:
        cmdId = msg[0]
        print(f"Received:  {msg.hex(' ').upper()}")

        # [0x90 - 0x94] [Status] acks for updates we sent, nothing to reply to
        if 0x90 <= cmdId <= 0x94:
            return

        # Pretend the command failed if the operator asked for it
        if self.fail_next:
            self.fail_next = False
            self.__reply_failed(cmdId)
            return

        # [0x01] [Distance in mm]
        if cmdId == 0x01:
            distance_mm = struct.unpack('<h', msg[1:3])[0]
            self.__move_relative(distance_mm)

        # [0x02] [Turn in degrees]
        elif cmdId == 0x02:
            degrees = struct.unpack('<h', msg[1:3])[0]
            self.__turn_relative(degrees)

        # [0x03] [X] [Y] [HEADING]
        elif cmdId == 0x03:
            self.__move_to(Pos.decode(bytearray(msg[1:13])), cmdId)

        # [0x04]
        elif cmdId == 0x04:
            self.__move_to(Pos(0, 0, 0), cmdId)

        # [0x05] -> [0x85] [Status] [X] [Y] [HEADING]
        elif cmdId == 0x05:
            self.__send(bytes([0x85, STATUS_SUCCESS]) + self.pose.encode())

        # [0x06] -> [0x86] [Status], then [0x12] once the sweep is done
        elif cmdId == 0x06:
            # Like the real CyBot, reply right away and send an Auto Scan Update when the sweep finishes
            self.__reply_success(cmdId)
            time.sleep(MOVE_DELAY)
            self.send_scan_update()

        # [0x08] -> [0x88] [Status] [Object list]
        elif cmdId == 0x08:
            self.__send(bytes([0x88, STATUS_SUCCESS]) + self.__encode_object_list())

        # [0x09] -> [0x89] [Status] [Distance in mm]
        elif cmdId == 0x09:
            self.__send(struct.pack('<BBf', 0x89, STATUS_SUCCESS, FAKE_DISTANCE_AHEAD))


    def __move_relative(self, distance_mm:int) -> None:
        heading = math.radians(self.pose.a)

        # Move in two halves, sending an Auto Move Update after each like the real CyBot would
        for _ in range(2):
            time.sleep(MOVE_DELAY / 2)
            self.pose.x += (distance_mm / 2) * math.cos(heading)
            self.pose.y += (distance_mm / 2) * math.sin(heading)
            self.send_move_update()

        self.__reply_success(0x01)

    def __turn_relative(self, degrees:int) -> None:
        time.sleep(MOVE_DELAY)

        # Counterclockwise is positive, keep the heading between 0 and 360
        self.pose.a = (self.pose.a + degrees) % 360
        self.send_move_update()

        self.__reply_success(0x02)

    def __move_to(self, target:Pos, cmdId:int) -> None:
        # Used by both Move To (0x03) and Return Home (0x04), so cmdId picks the reply
        time.sleep(MOVE_DELAY)
        self.pose = Pos(target.x, target.y, target.a)
        self.send_move_update()

        self.__reply_success(cmdId)


    def __reply_success(self, cmdId:int) -> None:
        # [0x8X] [Status], the reply ID is the command ID + 0x80
        self.__send(bytes([cmdId + 0x80, STATUS_SUCCESS]))

    def __reply_failed(self, cmdId:int) -> None:
        # A failed reply ends after the status byte
        self.__send(bytes([cmdId + 0x80, STATUS_FAILED]))

    def __encode_object_list(self) -> bytes:
        # [Object Count (2 bytes)] [Object list]
        out = bytearray(struct.pack('<H', len(FAKE_OBJECTS)))

        for obj in FAKE_OBJECTS:
            # Like the real CyBot, each object says where the CyBot was when it was scanned
            obj.scan_pos = Pos(self.pose.x, self.pose.y, self.pose.a)
            out.extend(obj.encode())

        return bytes(out)


    # CyBot -> Conductor updates (also triggered from the keyboard)

    def send_obstacle(self, bumper:int) -> None:
        # [0x10] [Bumper] [X] [Y] [HEADING]
        self.__send(bytes([0x10, bumper]) + self.pose.encode())

    def send_move_update(self) -> None:
        # [0x11] [X] [Y] [HEADING]
        self.__send(bytes([0x11]) + self.pose.encode())

    def send_scan_update(self) -> None:
        # [0x12] [Object list]
        self.__send(bytes([0x12]) + self.__encode_object_list())

    def send_border(self, border_type:int) -> None:
        # [0x13] [Border Type] [Border X] [Border Y], pretend the border is 30cm ahead
        heading = math.radians(self.pose.a)
        border_x = self.pose.x + 300 * math.cos(heading)
        border_y = self.pose.y + 300 * math.sin(heading)

        self.__send(struct.pack('<BBff', 0x13, border_type, border_x, border_y))

    def send_string(self, text:str) -> None:
        # [0x14] [length (unsigned short)] [string]
        data = text.encode('ascii')

        self.__send(struct.pack('<BH', 0x14, len(data)) + data)

    def send_stray_byte(self) -> None:
        # The Conductor should ignore this
        self.__send(bytes([0xFF]))


    def __send(self, data:bytes) -> None:
        if self.__conn is None:
            print("No Conductor connected")
            return

        with self.__send_lock:
            self.__conn.sendall(data)

        print(f"Sent:      {data.hex(' ').upper()}")


if __name__ == "__main__":
    cybot = FakeCyBot()

    server_thread = threading.Thread(target=cybot.serve)
    server_thread.daemon = True     # Allows thread to exit when main program closes
    server_thread.start()

    print("Keys: l/r/b = left/right/both bumper, u = scan update, x/w = black/white border,")
    print("      s = string message, m = move update, f = fail next command, g = stray byte,")
    print("      p = print pose, exit")

    while True:
        try:
            user_in = input()

            if user_in.lower() == 'exit':
                break

            for c in user_in:
                if c == 'l':
                    cybot.send_obstacle(0x01)
                elif c == 'r':
                    cybot.send_obstacle(0x02)
                elif c == 'b':
                    cybot.send_obstacle(0x03)
                elif c == 'u':
                    cybot.send_scan_update()
                elif c == 'x':
                    cybot.send_border(BORDER_BLACK)
                elif c == 'w':
                    cybot.send_border(BORDER_WHITE)
                elif c == 's':
                    cybot.send_string(FAKE_STRING)
                elif c == 'm':
                    cybot.send_move_update()
                elif c == 'f':
                    cybot.fail_next = True
                    print("Next command will fail")
                elif c == 'g':
                    cybot.send_stray_byte()
                elif c == 'p':
                    print(f"Pose: {cybot.pose}")
                else:
                    print(f"Unknown key: {c}")

        except (KeyboardInterrupt, EOFError):
            break

    print("Fake CyBot shut down.")
