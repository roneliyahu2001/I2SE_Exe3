import socket
import time

s = socket.create_connection(("127.0.0.1", 8765), timeout=30)
s.settimeout(30)

start = time.time()
s.sendall(b'{"cmd":"PING"}\n')
print(s.recv(1024).decode())
print(f"{time.time() - start:.2f} seconds")
s.close()