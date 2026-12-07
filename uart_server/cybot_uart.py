# cybot_uart.py
# Name: CyBot UART Handler
# Author: Max Miller

import socket
import threading
import queue
import time
from comms import CyBotComms

# How long to wait for each command's reply before giving up (seconds)
REPLY_TIMEOUTS_S = {
    0x01:	30,		# Move Relative
    0x02:	15,		# Turn Relative
    0x03:	60,		# Move To
    0x04:	60,		# Return Home
    0x05:	5,		# Get Position
    0x06:	30,		# Map (Scan)
    0x08:	5,		# Get Objects
    0x09:	5,		# Get Distance in Front
    0x67:   5       # Arrived  
}


# UART Handling class
class CybotUART:
    
    # Constructor that sets the host and port to use
    def __init__(self, host, port):

        # Configure host and port
        self.HOST = host
        self.PORT = port

        # Set initial state to the origin in manual mode
        self.cybot_pos = (0, 0, 0)
        self.auto_mode = False
        
        # Create reference to the Communication handler
        self.comms = CyBotComms()
        
        # Create message queues 
        self.updates = queue.Queue()
        self.replies = queue.Queue()

        # Create socket instance variable
        self.cybot_socket = None
        
        # Create the socket busy instance variable
        self.busy = False

        # The reply we're waiting for, and when to stop waiting for it
        self.expected_reply: int | None = None
        self.reply_deadline: float = 0.0

        # Both the UI thread and the listener thread send, so only let one send at a time
        self.send_lock = threading.Lock()

    # Background task that waits for and handles new server messages
    # Runs in a thread so it can receive messages quickly
    def receive_messages(self):
        # Runs forever
        while True:
            # Try to receive any new bytes
            try:
                # Require socket to have been initialized
                assert self.cybot_socket is not None
                
                # receive up to 1024 bytes
                raw = self.cybot_socket.recv(1024)
            except (ConnectionResetError, OSError):
                break

            # An empty read means the CyBot closed the connection
            if not raw:
                break
            
            # Load the message from the raw bytes
            self.comms.load_msg(raw)

            # Loop through each message, decode it, and handle it
            while not self.comms.empty():
                self.handle_msg(self.comms.decode_next())
    
    # Handle a message tuple provided by Comms:decode() or Comms:decode_next()
    def handle_msg(self, msg:tuple):
        # Command ID is always the first value in the tuple
        cmdId = msg[0]

        # Updates (0x10 - 0x14): hand to the conductor, then acknowledge right away
        if 0x10 <= cmdId <= 0x14:
            self.updates.put(msg)
            self.__send_bytes(CyBotComms.encode_ack(cmdId))
            return

        # Replies (0x81 - 0x89): only the reply to the command in flight frees it up
        # A late reply to a command that already timed out is still passed on, but doesn't free up the next command
        if cmdId == self.expected_reply:
            self.busy = False
            self.expected_reply = None

        self.replies.put(msg)

    # Send command to CyBot
    def send_command(self, cmd:bytes) -> bool:
        # Only one command can be sent at a time
        if self.busy:
            return False

        self.busy = True

        # If the command is 67, expect a reply of 0x96
        # because we think 67 is funny, so it needs to be special
        if (cmd[0] == 0x67):
            self.expected_reply = 0x96
            
        # Otherwise the reply ID is the command ID + 0x80
        else:
            self.expected_reply = cmd[0] + 0x80
            
        # Set the deadline for this command's reply
        self.reply_deadline = time.monotonic() + REPLY_TIMEOUTS_S[cmd[0]]

        # Send the bytes over the socket
        self.__send_bytes(cmd)
        
        return True

    # Check if there is a timeout of an expected reply
    def check_timeout(self) -> bool:
        # Nothing in flight, so nothing can time out
        if not self.busy:
            return False

        # Still within the time the command is allowed to take
        if time.monotonic() < self.reply_deadline:
            return False

        # Give up on the reply so new commands can be sent
        self.busy = False
        self.expected_reply = None
        return True

    # Send bytes over socket
    def __send_bytes(self, data:bytes):
        # This makes sure only one thread attempts to send at one time. 
        # Otherwise you get overlap
        with self.send_lock:
            # Make sure socket has been initialized
            assert self.cybot_socket is not None
            
            # Send all the bytes over the socket
            self.cybot_socket.sendall(data)

    # Connect to the socket
    def connect(self):
        # Initialize the socket
        self.cybot_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.cybot_socket.connect((self.HOST, self.PORT))

        # Start the listening thread
        self.listener_thread = threading.Thread(target=self.receive_messages)
        self.listener_thread.daemon = True  # Allows thread to exit when main program closes
        self.listener_thread.start()

    # Stop the socket
    def close(self):
        if self.cybot_socket:
            self.cybot_socket.close()
            
        # TODO: Stop the listening thread using threading.Event(), as suggested by w3 article
        return

    # Check if the cybot is in auto mode
    def isAutoMode(self) -> bool:
        return self.auto_mode

    # Get the CyBot's position in the form of a tuple of floats
    def getCyBotPos(self) -> tuple[float, float, float]:
        return self.cybot_pos


# Testing UART connection
# Only runs if this file is being directly executed
if __name__ == "__main__":

    # cybot = CybotUART("192.168.1.1", 288)
    cybot = CybotUART("127.0.0.1", 2880)
    cybot.connect()

    # Letter -> command, so this file can still be tested by hand
    test_cmds = {
        'w': CyBotComms.encode_move_relative(20),
        's': CyBotComms.encode_move_relative(-20),
        'a': CyBotComms.encode_turn_relative(45),		# Left (counterclockwise is positive)
        'd': CyBotComms.encode_turn_relative(-45),		# Right
        'm': CyBotComms.encode_scan(),
        'o': CyBotComms.encode_get_objects(),
        'q': CyBotComms.encode_get_position(),
        'r': CyBotComms.encode_return_home(),
        'f': CyBotComms.encode_get_distance()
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
