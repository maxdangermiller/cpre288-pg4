# comm_types.py
# Name: Communication Types
# Created by: Max Miller
from dataclasses import dataclass
import struct


# Stores Position and allows for encoding and decoding
@dataclass
class Pos:			    # 12 bytes
    x: float			# 4 bytes
    y: float			# 4 bytes
    a: float			# 4 bytes
    
    # Encode the position to a bytearray
    def encode(self) -> bytearray:
        # pack for little-endian
        return bytearray(struct.pack('<fff', self.x, self.y, self.a))
    
    # Decode a bytearray to a Pos object
    @classmethod
    def decode(cls, data: bytearray) -> Pos:
        if len(data) != Pos.size():
            raise ValueError
        
        # unpack from little-endian
        x, y, a = struct.unpack('<fff', data)
        
        return cls(x=x, y=y, a=a)
    
    # Get the size in bytes of a Pos object
    @classmethod
    def size(cls) -> int:
        return 12
    
    # To string method
    def __str__(self) -> str:
        return f"({self.x}, {self.y}, {self.a})"
    
    # To string when in an array
    def __repr__(self) -> str:
        return self.__str__()
    


# Stores an Object's Information and allows for encoding and decoding for UART
@dataclass
class ObjectInfo:		# 44 bytes
    num:int         	# 4 bytes
    mp:float			# 4 bytes
    s_dist:float		# 4 bytes
    ir_dist:float		# 4 bytes
    length:float		# 4 bytes
    
    pos:Pos		        # 12 bytes
    scan_pos:Pos	    # 12 bytes
        
    
    # Encode the ObjectInfo into a bytearray
    def encode(self) -> bytearray:
        out = bytearray()
        
        # Encode the position to a bytearray
        out.extend(struct.pack('<iffff', self.num, self.mp, self.s_dist, self.ir_dist, self.length))
        
        # add the position and scan_pos to the byte array using their encode methods
        out.extend(self.pos.encode())
        out.extend(self.scan_pos.encode())
        
        return out
    
    # Decode a byte array into an ObjectInfo
    @classmethod
    def decode(cls, data: bytearray) -> ObjectInfo:
        if len(data) != ObjectInfo.size():
            raise ValueError
        
        # unpack from little-endian
        num, mp, s_dist, ir_dist, length = struct.unpack('<iffff', data[0:20])
        
        pos = Pos.decode(data[20:32])
        scan_pos = Pos.decode(data[32:44])
        
        return cls(num=num, mp=mp, s_dist=s_dist, ir_dist=ir_dist, length=length, pos=pos, scan_pos=scan_pos)
    
    # Get the size in bytes of an ObjectInfo object
    @classmethod
    def size(cls) -> int:
        return 44

