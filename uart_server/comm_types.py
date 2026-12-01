from dataclasses import dataclass
import struct
from typing import Any


@dataclass
class Pos:			    # 12 bytes
    x: float			# 4 bytes
    y: float			# 4 bytes
    a: float			# 4 bytes
    
    def encode(self) -> bytearray:
        return bytearray(struct.pack('<fff', self.x, self.y, self.a))
    
    @classmethod
    def decode(cls, data: bytearray):
        if len(data) != Pos.size():
            raise ValueError
        
        x, y, a = struct.unpack('>fff', data)
        
        return cls(x=x, y=y, a=a)
 
    @classmethod
    def size(cls) -> int:
        return 12
    
    def __str__(self) -> str:
        return f"({self.x}, {self.y}, {self.a})"
    
    def __repr__(self) -> str:
        return self.__str__()
    


@dataclass
class ObjectInfo:		# 44 bytes
    num:int         	# 4 bytes
    mp:float			# 4 bytes
    s_dist:float		# 4 bytes
    ir_dist:float		# 4 bytes
    length:float		# 4 bytes
    
    pos:Pos		        # 12 bytes
    scan_pos:Pos	    # 12 bytes
        
    
    
    def encode(self) -> bytearray:
        out = bytearray()
        
        out.extend(struct.pack('<iffff', self.num, self.mp, self.s_dist, self.ir_dist, self.length))
        
        out.extend(self.pos.encode())
        out.extend(self.scan_pos.encode())
        
        return out
    
    @classmethod
    def decode(cls, data: bytearray):
        if len(data) != ObjectInfo.size():
            raise ValueError
        
        num, mp, s_dist, ir_dist, length = struct.unpack('>iffff', data[0:20])
        
        pos = Pos.decode(data[20:32])
        scan_pos = Pos.decode(data[32:44])
        
        return cls(num=num, mp=mp, s_dist=s_dist, ir_dist=ir_dist, length=length, pos=pos, scan_pos=scan_pos)
    
    @classmethod
    def size(cls) -> int:
        return 44

