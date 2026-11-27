import socket
import threading
from collections import deque
import numpy as np
import sys


class CybotUART:
    def __init__(self, host, port):

        self.HOST = host
        self.PORT = port

        self.last_cmd = ''
        self.cybot_pos = (0, 0, 0)
        self.map_listen = False
        self.auto_mode = False
        self.data_stack = deque()

    """Background task that waits for and handles new server messages."""
    def receive_messages(self):
        pending = ""
        
        while True:
            try:
                raw = self.cybot_socket.recv(1028)
                



            except (ConnectionResetError, OSError):
                break

    def connect(self):
        self.cybot_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.cybot_socket.connect((self.HOST, self.PORT))

        self.listener_thread = threading.Thread(target=self.receive_messages)
        self.listener_thread.daemon = True  # Allows thread to exit when main program closes
        self.listener_thread.start()

    def close(self):
        if self.cybot_socket:
            self.cybot_socket.close()

    def send(self, cmd:str):
        for c in cmd:
            self.handle_cmd(c)
            self.cybot_socket.send(c.encode())	
            self.last_cmd = c

    def handle_cmd(self, cmd:str):

        if cmd == 'm' or cmd == 'z':
            self.map_listen = True

        elif cmd == 'h' and self.auto_mode:
            self.map_listen = True

        elif cmd == 't':
            self.auto_mode = not self.auto_mode

    def isAutoMode(self) -> bool:
        return self.auto_mode

    def shouldMapListen(self) -> bool:
        return self.map_listen

    def getDataStack(self) -> deque:
        return self.data_stack

    def getCyBotPos(self) -> tuple[float, float, float]:
        return self.cybot_pos


if __name__ == "__main__":

    cybot = CybotUART("192.168.1.1", 288)
    cybot.connect()

    print("Ready to send messages. Type your text and press Enter.")

    while True:
        try:
            user_in = input("> ")
            if user_in.lower() == 'exit':
                break

            for cmd in user_in:
                cybot.send(cmd)
            
        except (KeyboardInterrupt, BrokenPipeError):
            break

    cybot.close()
    print("Client shutdown cleanly.")
