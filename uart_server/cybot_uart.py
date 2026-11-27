import socket
import threading
import queue
from comms import (
    CyBotComms,
    encode_ack,
    encode_move_relative,
    encode_turn_relative,
    encode_return_home,
    encode_get_position,
    encode_scan,
    encode_get_objects,
    encode_get_distance
)


class CybotUART:
    def __init__(self, host, port):

        self.HOST = host
        self.PORT = port

        self.cybot_pos = (0, 0, 0)
        self.auto_mode = False
        
        self.comms = CyBotComms()
        self.updates = queue.Queue()
        self.replies = queue.Queue()

        self.cybot_socket = None
        self.busy = False

        # Both the UI thread and the listener thread send, so only let one send at a time
        self.send_lock = threading.Lock()

    """Background task that waits for and handles new server messages."""
    def receive_messages(self):
        while True:
            try:
                assert self.cybot_socket is not None
                raw = self.cybot_socket.recv(1024)
            except (ConnectionResetError, OSError):
                break

            # An empty read means the CyBot closed the connection
            if not raw:
                break

            self.comms.load_msg(raw)

            while not self.comms.empty():
                self.handle_msg(self.comms.decode_next())
                
    def handle_msg(self, msg:tuple):
        cmdId = msg[0]

        # Updates (0x10 - 0x13): hand to the conductor, then acknowledge right away
        if 0x10 <= cmdId <= 0x13:
            self.updates.put(msg)
            self.__send_bytes(encode_ack(cmdId))
            return

        # Replies (0x81 - 0x89): the command in flight has finished
        self.busy = False
        self.replies.put(msg)

    def send_command(self, cmd:bytes) -> bool:
        # Only one command can be in flight at a time
        if self.busy:
            return False

        self.busy = True
        self.__send_bytes(cmd)
        return True

    def __send_bytes(self, data:bytes):
        with self.send_lock:
            assert self.cybot_socket is not None
            self.cybot_socket.sendall(data)

    def connect(self):
        self.cybot_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.cybot_socket.connect((self.HOST, self.PORT))

        self.listener_thread = threading.Thread(target=self.receive_messages)
        self.listener_thread.daemon = True  # Allows thread to exit when main program closes
        self.listener_thread.start()

    def close(self):
        if self.cybot_socket:
            self.cybot_socket.close()

    def isAutoMode(self) -> bool:
        return self.auto_mode

    def getCyBotPos(self) -> tuple[float, float, float]:
        return self.cybot_pos


if __name__ == "__main__":

    # cybot = CybotUART("192.168.1.1", 288)
    cybot = CybotUART("127.0.0.1", 2880)
    cybot.connect()

    # Letter -> command, so this file can still be tested by hand
    test_cmds = {
        'w': encode_move_relative(20),
        's': encode_move_relative(-20),
        'a': encode_turn_relative(45),		# Left (counterclockwise is positive)
        'd': encode_turn_relative(-45),		# Right
        'm': encode_scan(),
        'o': encode_get_objects(),
        'q': encode_get_position(),
        'r': encode_return_home(),
        'f': encode_get_distance()
    }

    print("Ready. Type a letter and press Enter (press Enter alone to see new messages).")

    while True:
        try:
            user_in = input("> ")
            if user_in.lower() == 'exit':
                break

            for c in user_in:
                if c not in test_cmds:
                    print(f"Unknown command: {c}")
                elif not cybot.send_command(test_cmds[c]):
                    print("Busy, still waiting on the last reply")

            # Show anything the CyBot sent since the last Enter
            while not cybot.replies.empty():
                print(f"Reply:  {cybot.replies.get()}")
            while not cybot.updates.empty():
                print(f"Update: {cybot.updates.get()}")

        except (KeyboardInterrupt, BrokenPipeError):
            break

    cybot.close()
    print("Client shutdown cleanly.")
